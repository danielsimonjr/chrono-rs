#!/usr/bin/env bash
# Chrono Pac89Tire, TMsimpleTire and Pac02Tire on prescribed wheel states.
# Writes pac89.csv, tmsimple.csv and pac02.csv into OUT. The column layout is in
# tire-handling-rig.h. The first column is the variant:
#   pac89:    0 HMMWV_Pac89Tire.json, 1 suv_Pac89Tire.json
#   tmsimple: 0 HMMWV load index 108 (truck), 1 VW bus full parameters,
#             2 VW bus load index (passenger), 3 load index past the table with
#             inflation pressures (truck), 4 bearing capacity (passenger)
#   pac02:    stock library, then a copy that applies the documented behaviour
#             (the camber assignment, the pressure terms and PDX3, see
#             rust/src/wheel/pac02.rs). 0 HMMWV left, 1 HMMWV right, 2 VW bus
#             explicit JSON, 3..7 HMMWV TIR with USE_MODE 1, 2, 3, 4 without the
#             friction ellipse, 0; 10 HMMWV left, 11 HMMWV right, 12 HMMWV
#             USE_MODE 4 without the friction ellipse, all documented.
# Usage: bash tire-handling.sh BUILD OUT
# The vehicle data path is the data/vehicle directory of this worktree.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
build=$(realpath "${1:?Provide the Chrono shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
data=$(cd "$here/../../../data/vehicle" && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tire-handling.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <sstream>
#include <string>
#include "tire-handling-rig.h"
// The vehicle library is not linked: the sources of the classes under test and of their
// bases are compiled into this program, as in tire-tmeasy.sh.
#include "chrono_vehicle/ChPart.cpp"
#include "chrono_vehicle/ChSubsysDefs.cpp"
#include "chrono_vehicle/ChVehicleDataPath.cpp"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChTire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/ChForceElementTire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/ChPac89Tire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac89Tire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/ChPac02Tire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac02Tire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMsimpleTire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/TMsimpleTire.cpp"
#include "chrono_thirdparty/rapidjson/document.h"

using namespace chrono;
using namespace chrono::vehicle;

// Exposes the bristles, which every handling tire keeps as internal states.
template <class T>
struct Probe : T {
    using T::T;
    ChVector2d bristles() const {
        ChVector2d v;
        this->GetInternalStates(v);
        return v;
    }
};

// Pac02Tire with the behaviour of its documentation. The formulas stay those of
// ChPac02Tire. This class supplies what the library loses:
//  - the camber angle in the vertical force and in Advance (the assignment of
//    m_states.gamma is missing),
//  - the pressure ratio of the present parameters, not that of the last step,
//  - the pressure terms and QSY1 of a TIR file that gives IP and IP_NOM,
//  - PDX3, which the TIR reader never loads.
class Documented : public Pac02Tire {
  public:
    Documented(const std::string& json, const std::string& tir) : Pac02Tire(json), m_tir(tir) {}
    ChVector2d bristles() const {
        ChVector2d v;
        GetInternalStates(v);
        return v;
    }
    void SetMFParams() override {
        Pac02Tire::SetMFParams();
        if (m_tir.empty())
            return;
        std::ifstream in(m_tir);
        std::string line;
        bool ip = false, ip_nom = false;
        std::vector<std::pair<std::string, double>> found;
        const char* keys[] = {"PPX1", "PPX2", "PPX3", "PPX4", "PPY1", "PPY2", "PPY3", "PPY4",
                              "QSY1", "QSY2", "QSY8", "QPFZ1", "PDX3"};
        while (std::getline(in, line)) {
            size_t b = line.find_first_not_of(" \t");
            if (b == std::string::npos || line[b] == '$' || line[b] == '!')
                continue;
            size_t eq = line.find('=');
            if (eq == std::string::npos)
                continue;
            std::string key = line.substr(b, eq - b);
            key = key.substr(0, key.find_first_of(" \t"));
            if (key == "IP")
                ip = true;
            if (key == "IP_NOM")
                ip_nom = true;
            for (auto k : keys)
                if (key == k)
                    found.push_back({key, std::stod(line.substr(eq + 1))});
        }
        for (auto& kv : found) {
            if (kv.first == "PDX3") {
                m_par.PDX3 = kv.second;
            } else if (ip && ip_nom) {
                double* slot = kv.first == "PPX1" ? &m_par.PPX1 : kv.first == "PPX2" ? &m_par.PPX2
                             : kv.first == "PPX3" ? &m_par.PPX3 : kv.first == "PPX4" ? &m_par.PPX4
                             : kv.first == "PPY1" ? &m_par.PPY1 : kv.first == "PPY2" ? &m_par.PPY2
                             : kv.first == "PPY3" ? &m_par.PPY3 : kv.first == "PPY4" ? &m_par.PPY4
                             : kv.first == "QSY1" ? &m_par.QSY1 : kv.first == "QSY2" ? &m_par.QSY2
                             : kv.first == "QSY8" ? &m_par.QSY8 : &m_par.QPFZ1;
                *slot = kv.second;
            }
        }
        SetModes();
    }
    void SetModes() {
        if (mode >= 0)
            m_use_mode = mode;
        if (ellipse >= 0)
            m_use_friction_ellipsis = ellipse != 0;
    }
    double GetNormalStiffnessForce(double depth) const override {
        // Same expression as ChPac02Tire::GetNormalStiffnessForce with the
        // current camber and the pressure ratio of the parameters.
        double R0 = m_par.UNLOADED_RADIUS;
        double gamma = std::max(-m_gamma_limit, std::min(m_gamma_limit, GetCamberAngle()));
        double pi0 = m_par.IP_NOM * m_par.LIP;
        double dpi = (m_par.IP - pi0) / pi0;
        double Fc = (1.0) * (m_par.QFZ1 * depth / R0 + m_par.QFZ2 * std::pow(depth / R0, 2) +
                             m_par.QFZ3 * std::pow(gamma, 2) * depth / R0) *
                    (1.0 + m_par.QPFZ1 * dpi) * m_par.LCZ * m_par.FNOMIN;
        double Fb = 0;
        if (m_bottoming_table_found)
            Fb = const_cast<ChFunctionInterp&>(m_bott_map).GetVal(depth);
        return Fc + Fb;
    }
    void Advance(double step) override {
        m_states.gamma = std::max(-m_gamma_limit, std::min(m_gamma_limit, GetCamberAngle()));
        Pac02Tire::Advance(step);
    }
    int mode = -1;
    int ellipse = -1;

  private:
    std::string m_tir;
};

class Variant02 : public Pac02Tire {
  public:
    Variant02(const std::string& json, int mode, int ellipse) : Pac02Tire(json), mode(mode), ellipse(ellipse) {}
    ChVector2d bristles() const {
        ChVector2d v;
        GetInternalStates(v);
        return v;
    }
    void SetMFParams() override {
        Pac02Tire::SetMFParams();
        if (mode >= 0)
            m_use_mode = mode;
        if (ellipse >= 0)
            m_use_friction_ellipsis = ellipse != 0;
    }
    int mode, ellipse;
};

static std::string tire_file(const std::string& data, const std::string& rel) {
    return data + "/" + rel;
}

int main(int, char** argv) {
    const std::string data = argv[4];
    SetVehicleDataPath(data);
    std::ofstream pac89(argv[1]), tms(argv[2]), pac02(argv[3]);
    for (auto* f : {&pac89, &tms, &pac02})
        *f << std::setprecision(17);

    int variant = 0;
    for (std::string rel : {"hmmwv/tire/HMMWV_Pac89Tire.json", "Nissan_Patrol/json/suv_Pac89Tire.json"}) {
        auto tire = chrono_types::make_shared<Probe<Pac89Tire>>(tire_file(data, rel));
        rig::run(pac89, variant++, tire, LEFT, [&] { return tire->bristles(); },
                 [&] { return std::array<double, 2>{tire->GetLongitudinalSlip_internal(), tire->GetSlipAngle_internal()}; });
    }

    auto tms_run = [&](int v, std::shared_ptr<Probe<TMsimpleTire>> tire) {
        rig::run(tms, v, tire, LEFT, [&] { return tire->bristles(); },
                 [&] { return std::array<double, 2>{tire->GetLongitudinalSlip_internal(), tire->GetSlipAngle_internal()}; });
    };
    tms_run(0, chrono_types::make_shared<Probe<TMsimpleTire>>(tire_file(data, "hmmwv/tire/HMMWV_TMsimpleTire.json")));
    tms_run(1, chrono_types::make_shared<Probe<TMsimpleTire>>(tire_file(data, "VW_microbus/json/van_TMsimpleTireFull.json")));
    tms_run(2, chrono_types::make_shared<Probe<TMsimpleTire>>(tire_file(data, "VW_microbus/json/van_TMsimpleTire.json")));
    const char* custom[] = {
        R"({"Name":"t","Type":"Tire","Template":"TMsimpleTire",
            "Design":{"Unloaded Radius [m]":0.4699,"Mass [kg]":37.6,"Inertia [kg.m2]":[3.84,6.69,3.84],
                      "Width [m]":0.3175,"Rim Radius [m]":0.2095},
            "Vehicle Type":"Truck","Load Index":400,
            "Inflation Pressure Design [Pa]":500000,"Inflation Pressure Use [Pa]":400000,
            "Rolling Resistance Coefficient":0.02,"Coefficient of Friction":0.7})",
        R"({"Name":"t","Type":"Tire","Template":"TMsimpleTire",
            "Design":{"Unloaded Radius [m]":0.376,"Mass [kg]":19.8,"Inertia [kg.m2]":[1.2369,2.22357,1.2369],
                      "Width [m]":0.185,"Rim Radius [m]":0.1778},
            "Vehicle Type":"Passenger","Maximum Bearing Capacity [N]":8500.0})"};
    for (int i = 0; i < 2; ++i) {
        rapidjson::Document d;
        d.Parse(custom[i]);
        tms_run(3 + i, chrono_types::make_shared<Probe<TMsimpleTire>>(d));
    }

    const std::string hmmwv = tire_file(data, "hmmwv/tire/HMMWV_Pac02Tire.json");
    const std::string hmmwv_tir = tire_file(data, "hmmwv/tire/HMMWV_Pac02Tire.tir");
    const std::string van = tire_file(data, "VW_microbus/json/van_Pac02Tire.json");
    auto run02 = [&](int v, auto tire, VehicleSide side) {
        rig::run(pac02, v, tire, side, [&] { return tire->bristles(); },
                 [&] { return std::array<double, 2>{tire->GetLongitudinalSlip_internal(), tire->GetSlipAngle_internal()}; });
    };
    run02(0, chrono_types::make_shared<Variant02>(hmmwv, -1, -1), LEFT);
    run02(1, chrono_types::make_shared<Variant02>(hmmwv, -1, -1), RIGHT);
    run02(2, chrono_types::make_shared<Variant02>(van, -1, -1), LEFT);
    run02(3, chrono_types::make_shared<Variant02>(hmmwv, 1, -1), LEFT);
    run02(4, chrono_types::make_shared<Variant02>(hmmwv, 2, -1), LEFT);
    run02(5, chrono_types::make_shared<Variant02>(hmmwv, 3, -1), LEFT);
    run02(6, chrono_types::make_shared<Variant02>(hmmwv, 4, 0), LEFT);
    run02(7, chrono_types::make_shared<Variant02>(hmmwv, 0, -1), LEFT);
    auto doc = [&](int v, VehicleSide side, int mode, int ellipse) {
        auto t = chrono_types::make_shared<Documented>(hmmwv, hmmwv_tir);
        t->mode = mode;
        t->ellipse = ellipse;
        run02(v, t, side);
    };
    doc(10, LEFT, -1, -1);
    doc(11, RIGHT, -1, -1);
    doc(12, LEFT, 4, 0);
    if (!pac89 || !tms || !pac02)
        throw std::runtime_error("failed to write the sweeps");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$here" -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/pac89.csv" "$out/tmsimple.csv" "$out/pac02.csv" "$data"
