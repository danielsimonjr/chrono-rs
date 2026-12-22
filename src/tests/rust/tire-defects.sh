#!/usr/bin/env bash
# Probes of the defects that the Rust handling tires (Pac89, TMsimple, Pac02) correct, on the
# compiled C++ classes. Writes defects.csv into OUT: headerless rows
#   defect, case, quantity, value
# with 17 significant digits. The defect numbers are those of the lane report.
#   1  Pac02 camber: m_states.gamma stays 0 while ChTire reports the camber.
#   2  Pac02 TIR [TIRE_CONDITIONS] is never found: pressure terms and QSY1 are zeroed.
#   3  Pac02 TIR reader: PDX3 is not loaded.
#   4  Pac02 vertical force reads the pressure ratio of the previous step.
#   5  Exactly zero normal force: Pac89, TMsimple and Pac02 divide zero by zero.
#   6  TMsimple at exactly zero slip with a spinning wheel: 0/0 in the slip direction.
#   7  Pac02 friction ellipse at exactly zero slip.
#   8  TMsimple bottoming radius above the unloaded radius: vertical force at zero depth.
#   10 TIR reader: the comment cut drops the character before the dollar sign.
# Usage: bash tire-defects.sh BUILD OUT
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
build=$(realpath "${1:?Provide the Chrono shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
data="$root/data/vehicle"
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tire-defects.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include "tire-handling-rig.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac89Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac02Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/TMsimpleTire.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_thirdparty/rapidjson/istreamwrapper.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;
static void put(int defect, const std::string& name, const std::string& what, double v) {
    csv << defect << ',' << name << ',' << what << ',' << v << '\n';
}

// One wheel with a prescribed pose, as in the sweep rig.
struct Stand {
    ChSystemNSC sys;
    rig::Flat track;
    std::shared_ptr<ChSpindle> spindle = chrono_types::make_shared<ChSpindle>();
    std::shared_ptr<rig::Rim> rim = chrono_types::make_shared<rig::Rim>();
    std::shared_ptr<ChTire> tire;
    double time = 0;
    explicit Stand(std::shared_ptr<ChTire> t, VehicleSide side = LEFT) : tire(t) {
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        sys.AddBody(spindle);
        rim->Initialize(nullptr, spindle, side);
        tire->Initialize(rim);
    }
    TerrainForce go(double z, double camber, double vx, double vy, double vz, double spin, float mu = 0.8f) {
        track.mu = mu;
        spindle->SetPos({0, 0, z});
        spindle->SetRot(QuatFromAngleX(camber));
        spindle->SetPosDt({vx, vy, vz});
        spindle->SetAngVelLocal({0, spin, 0});
        tire->SetStepsize(1e-3);
        tire->Synchronize(time, track);
        tire->Advance(1e-3);
        time += 1e-3;
        return tire->ReportTireForce(&track);
    }
};

// One loaded rolling step, so that the next step does not start from the state of a new tire.
static void warm(Stand& s) {
    const double r0 = s.tire->GetRadius();
    s.go(r0 - 0.025, 0, 2, 0.1, 0, 2 / r0);
}

static bool finite(const TerrainForce& f) {
    return std::isfinite(f.force.x()) && std::isfinite(f.force.y()) && std::isfinite(f.force.z()) &&
           std::isfinite(f.moment.x()) && std::isfinite(f.moment.y()) && std::isfinite(f.moment.z());
}

struct Probe02 : Pac02Tire {
    using Pac02Tire::Pac02Tire;
    double gamma() const { return m_states.gamma; }
    double dpi() const { return m_states.dpi; }
    bool conditions() const { return m_tire_conditions_found; }
    const MFCoeff& par() const { return m_par; }
    double stiffness(double depth) const { return GetNormalStiffnessForce(depth); }
    // Writes a NaN into one member of the states that the constructor leaves uninitialised.
    static constexpr int kStates = 12;
    const char* poison(int i) {
        double* slot[kStates] = {&m_states.mu_scale, &m_states.mu_road,   &m_states.grip_sat_x, &m_states.grip_sat_y,
                                 &m_states.kappa,    &m_states.alpha,     &m_states.gamma,      &m_states.vx,
                                 &m_states.Fz0_prime, &m_states.dfz0,     &m_states.Pi0_prime,  &m_states.dpi};
        const char* name[kStates] = {"mu_scale", "mu_road", "grip_sat_x", "grip_sat_y", "kappa", "alpha",
                                     "gamma",    "vx",      "Fz0_prime",  "dfz0",       "Pi0_prime", "dpi"};
        *slot[i] = NAN;
        return name[i];
    }
};
struct ProbeTMS : TMsimpleTire {
    using TMsimpleTire::TMsimpleTire;
    double stiffness(double depth) const { return GetNormalStiffnessForce(depth); }
    double damping(double depth, double velocity) const { return GetNormalDampingForce(depth, velocity); }
};
template <class T>
struct Zero : T {
    using T::T;
    double GetNormalStiffnessForce(double) const override { return 0; }
    double GetNormalDampingForce(double, double) const override { return 0; }
};

static std::string json_text(const std::string& file) {
    std::ifstream in(file);
    std::stringstream s;
    s << in.rdbuf();
    return s.str();
}

// Value of `key` in a TIR file, with the comment cut done correctly.
static double tir_value(const std::string& file, const std::string& key) {
    std::ifstream in(file);
    std::string line;
    while (std::getline(in, line)) {
        size_t b = line.find_first_not_of(" \t");
        if (b == std::string::npos || line.compare(b, key.size(), key) != 0)
            continue;
        size_t e = b + key.size();
        if (e < line.size() && line[e] != ' ' && line[e] != '\t' && line[e] != '=')
            continue;
        size_t eq = line.find('=', e);
        if (eq == std::string::npos)
            continue;
        return std::stod(line.substr(eq + 1, line.find('$', eq) - eq - 1));
    }
    return NAN;
}

int main(int, char** argv) {
    const std::string data = argv[2];
    SetVehicleDataPath(data + "/");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    // Nissan_Patrol/json/suv_Pac02Tire.json is left out: it names suv/json/suv_Pac02Tire.tir, which
    // does not exist, and the C++ throws when it loads the file.
    const char* pac02_files[] = {"hmmwv/tire/HMMWV_Pac02Tire.json", "citybus/tire/CityBus_Pac02Tire.json",
                                 "sedan/tire/Sedan_Pac02Tire.json", "uaz/tire/UAZBUS_Pac02Tire.json",
                                 "audi/json/audi_Pac02Tire.json", "Polaris/Polaris_Pac02Tire.json",
                                 "VW_microbus/json/van_Pac02Tire.json",
                                 "VW_microbus/json/van_Pac02Tire_extTIR.json"};

    // 1 and 2 and 3 and 4: Pac02 states and parameters of every shipped description.
    for (const char* rel : pac02_files) {
        const std::string name = rel;
        auto tire = chrono_types::make_shared<Probe02>(data + "/" + rel);
        Stand stand(tire);
        const auto& p = tire->par();
        std::string tir;
        {
            rapidjson::Document d;
            d.Parse(json_text(data + "/" + rel).c_str());
            if (d.HasMember("TIR Specification File"))
                tir = data + "/" + d["TIR Specification File"].GetString();
        }
        put(2, name, "conditions found", tire->conditions());
        for (auto key : {"QSY1", "QSY2", "QSY8", "QPFZ1", "PPX1", "PPY1", "PDX3"}) {
            double loaded = std::string(key) == "QSY1"    ? p.QSY1
                            : std::string(key) == "QSY2"  ? p.QSY2
                            : std::string(key) == "QSY8"  ? p.QSY8
                            : std::string(key) == "QPFZ1" ? p.QPFZ1
                            : std::string(key) == "PPX1"  ? p.PPX1
                            : std::string(key) == "PPY1"  ? p.PPY1
                                                          : p.PDX3;
            put(std::string(key) == "PDX3" ? 3 : 2, name, std::string(key) + " loaded", loaded);
            if (!tir.empty())
                put(std::string(key) == "PDX3" ? 3 : 2, name, std::string(key) + " in the TIR file", tir_value(tir, key));
        }
        // Camber: the force step reads gamma, which stays zero.
        put(1, name, "gamma before the step", tire->gamma());
        stand.go(tire->GetRadius() - 0.03, 0.075, 4, 0.4, 0, 4 / (0.95 * tire->GetRadius()));
        put(1, name, "ChTire camber of the step", tire->GetCamberAngle());
        put(1, name, "gamma state after the step", tire->gamma());
        // Pressure ratio: the first loaded step after a flight step reads the value 1 that the flight sets.
        put(4, name, "dpi after Initialize", tire->dpi());
        Stand second(chrono_types::make_shared<Probe02>(data + "/" + rel));
        auto* t2 = static_cast<Probe02*>(second.tire.get());
        const double r0 = t2->GetRadius();
        for (int k = 0; k < 3; ++k) {
            auto f = second.go(r0 - 0.025, 0, 0, 0, 0, 0);
            put(4, name, "Fz of loaded step " + std::to_string(k), f.force.z());
            put(4, name, "dpi after loaded step " + std::to_string(k), t2->dpi());
        }
        second.go(r0 + 0.1, 0, 0, 0, 0, 0);
        put(4, name, "dpi after the flight step", t2->dpi());
        for (int k = 0; k < 2; ++k) {
            auto f = second.go(r0 - 0.025, 0, 0, 0, 0, 0);
            put(4, name, "Fz of step " + std::to_string(k) + " after the flight", f.force.z());
        }
    }

    // 5: exactly zero normal force.
    {
        auto run = [&](const std::string& name, std::shared_ptr<ChTire> tire) {
            Stand stand(tire);
            const double r0 = tire->GetRadius();
            auto f = stand.go(r0 - 0.025, 0, 3, 0.3, 0, 3 / (0.95 * r0));
            put(5, name, "finite", finite(f));
            put(5, name, "Fx", f.force.x());
            put(5, name, "Fy", f.force.y());
            put(5, name, "Fz", f.force.z());
            put(5, name, "Mz", f.moment.z());
        };
        run("Pac89", chrono_types::make_shared<Zero<Pac89Tire>>(data + "/hmmwv/tire/HMMWV_Pac89Tire.json"));
        // TMsimpleTire declares its vertical force final. A sinking speed that cancels the spring
        // force exactly gives the same input: the damping force is found among the neighbours of
        // the speed that solves stiffness + damping = 0.
        {
            auto tire = chrono_types::make_shared<ProbeTMS>(data + "/hmmwv/tire/HMMWV_TMsimpleTire.json");
            Stand stand(tire);
            const double r0 = tire->GetRadius();
            const double z = r0 - 0.025;
            stand.go(z, 0, 3, 0.3, 0, 3 / (0.95 * r0));
            const double depth = tire->GetDeflection();
            const double vz0 = tire->stiffness(depth) / tire->damping(depth, 1.0);
            double vz = vz0;
            int found = 0;
            put(5, "TMsimple", "spring force at the probe depth", tire->stiffness(depth));
            put(5, "TMsimple", "residual load at the solved speed", tire->stiffness(depth) + tire->damping(depth, -vz0));
            for (int k = -4096; k <= 4096 && !found; ++k) {
                double w = vz0;
                for (int i = 0; i < std::abs(k); ++i)
                    w = std::nextafter(w, k < 0 ? -1e9 : 1e9);
                if (tire->stiffness(depth) + tire->damping(depth, -w) == 0.0) {
                    vz = w;
                    found = 1;
                }
            }
            put(5, "TMsimple", "exact zero vertical load found", found);
            if (found) {
                auto f = stand.go(z, 0, 3, 0.3, vz, 3 / (0.95 * r0));
                put(5, "TMsimple", "finite", finite(f));
                put(5, "TMsimple", "Fx", f.force.x());
                put(5, "TMsimple", "Fy", f.force.y());
                put(5, "TMsimple", "Fz", f.force.z());
                put(5, "TMsimple", "Mz", f.moment.z());
            }
        }
        run("Pac02", chrono_types::make_shared<Zero<Pac02Tire>>(data + "/hmmwv/tire/HMMWV_Pac02Tire.json"));
    }

    // 6: TMsimple at exactly zero slip with a spinning wheel. The spin that makes vx - omega R_eff
    // exactly zero is searched among the neighbours of vx / R_eff.
    for (const char* rel : {"hmmwv/tire/HMMWV_TMsimpleTire.json", "VW_microbus/json/van_TMsimpleTire.json"}) {
        const std::string name = rel;
        double r_eff;
        {
            Stand probe(chrono_types::make_shared<TMsimpleTire>(data + "/" + rel));
            const double r0 = probe.tire->GetRadius();
            probe.go(r0 - 0.025, 0, 3, 0, 0, 3 / r0);
            r_eff = probe.tire->GetRadius();
        }
        double omega = 3 / r_eff;
        for (int warmed : {0, 1}) {
        const std::string label = warmed ? " after a warm-up step" : " on the first step";
        int hits = 0, nan_hits = 0;
        double first = 0;
        for (int k = -8; k <= 8; ++k) {
            double w = omega;
            for (int i = 0; i < std::abs(k); ++i)
                w = std::nextafter(w, k < 0 ? 0.0 : 1e9);
            auto tire = chrono_types::make_shared<TMsimpleTire>(data + "/" + rel);
            Stand stand(tire);
            const double r0 = tire->GetRadius();
            if (warmed)
                warm(stand);
            auto f = stand.go(r0 - 0.025, 0, 3, 0, 0, w);
            if (3 - w * r_eff == 0) {
                ++hits;
                put(6, name, "Fx at an exact zero" + label, f.force.x());
                put(6, name, "Fz at an exact zero" + label, f.force.z());
                put(6, name, "slip ratio at an exact zero" + label, tire->GetLongitudinalSlip_internal());
                put(6, name, "R_eff at an exact zero" + label, tire->GetRadius());
                put(6, name, "R_eff of the probe step" + label, r_eff);
                if (!finite(f)) {
                    if (nan_hits++ == 0)
                        first = w;
                }
            }
        }
        put(6, name, "spins with vx - omega R_eff exactly 0" + label, hits);
        put(6, name, "of these with a non-finite force" + label, nan_hits);
        put(6, name, "first such spin [rad/s]" + label, first);
        }
    }

    // 7: Pac02 friction ellipse at standstill and at exactly zero slip.
    for (const char* rel : pac02_files) {
        const std::string name = rel;
        for (int warmed : {0, 1}) {
            const std::string label = warmed ? " after a warm-up step" : " on the first step";
            Stand stand(chrono_types::make_shared<Pac02Tire>(data + "/" + rel));
            const double r0 = stand.tire->GetRadius();
            if (warmed)
                warm(stand);
            auto f = stand.go(r0 - 0.025, 0, 0, 0, 0, 0);
            put(7, name, "standstill finite" + label, finite(f));
            put(7, name, "standstill Fx" + label, f.force.x());
            put(7, name, "standstill Fy" + label, f.force.y());
            put(7, name, "standstill Fz" + label, f.force.z());
            put(7, name, "standstill Mx" + label, f.moment.x());
            put(7, name, "standstill My" + label, f.moment.y());
            put(7, name, "standstill Mz" + label, f.moment.z());
        }
        double r_eff;
        {
            Stand probe(chrono_types::make_shared<Pac02Tire>(data + "/" + rel));
            const double r0 = probe.tire->GetRadius();
            probe.go(r0 - 0.025, 0, 3, 0, 0, 3 / r0);
            r_eff = probe.tire->GetRadius();
        }
        for (int warmed : {0, 1}) {
            const std::string label = warmed ? " after a warm-up step" : " on the first step";
            int hits = 0, nan_hits = 0;
            for (int k = -8; k <= 8; ++k) {
                double w = 3 / r_eff;
                for (int i = 0; i < std::abs(k); ++i)
                    w = std::nextafter(w, k < 0 ? 0.0 : 1e9);
                Stand stand(chrono_types::make_shared<Pac02Tire>(data + "/" + rel));
                const double r0 = stand.tire->GetRadius();
                if (warmed)
                    warm(stand);
                auto f = stand.go(r0 - 0.025, 0, 3, 0, 0, w);
                if (3 - w * r_eff == 0) {
                    ++hits;
                    nan_hits += !finite(f);
                }
            }
            put(7, name, "zero-slip spins" + label, hits);
            put(7, name, "of these with a non-finite force" + label, nan_hits);
        }
    }

    // 7, history: the same standstill reached through the first rows of the sweep rig.
    for (int upto : {1, 3, 6}) {
        Stand stand(chrono_types::make_shared<Pac02Tire>(data + "/hmmwv/tire/HMMWV_Pac02Tire.json"));
        auto rows = rig::sweep(stand.tire->GetRadius());
        for (int i = 0; i < upto; ++i)
            stand.go(rows[i].z, rows[i].camber, rows[i].vx, rows[i].vy, rows[i].vz, rows[i].spin, rows[i].mu);
        auto f = stand.go(rows[7].z, rows[7].camber, rows[7].vx, rows[7].vy, rows[7].vz, rows[7].spin, rows[7].mu);
        const std::string label = " after " + std::to_string(upto) + " sweep rows";
        put(7, "HMMWV history", "standstill Fx" + label, f.force.x());
        put(7, "HMMWV history", "standstill My" + label, f.moment.y());
        put(7, "HMMWV history", "standstill Mz" + label, f.moment.z());
    }

    // 11: members of the Pac02 states that the constructor leaves uninitialised. A NaN in one of them
    // before the first step shows which are read before they are written.
    for (int i = 0; i < Probe02::kStates; ++i) {
        auto tire = chrono_types::make_shared<Probe02>(data + "/hmmwv/tire/HMMWV_Pac02Tire.json");
        Stand stand(tire);
        const std::string name = tire->poison(i);
        const double r0 = tire->GetRadius();
        auto f = stand.go(r0 - 0.025, 0, 0, 0, 0, 0);
        put(11, name, "non-finite force or moment after a NaN before the first step", !finite(f));
    }

    // 8: TMsimple vertical force at zero depth when the bottoming radius exceeds the unloaded radius.
    for (const char* rel : {"VW_microbus/json/van_TMsimpleTireFull.json", "hmmwv/tire/HMMWV_TMsimpleTire.json"}) {
        auto tire = chrono_types::make_shared<ProbeTMS>(data + "/" + rel);
        Stand stand(tire);
        for (double depth : {0.0, 0.005, 0.02, 0.05})
            put(8, rel, "force at depth " + std::to_string(depth), tire->stiffness(depth));
    }

    // 10: TIR comment cut. A copy of the HMMWV file with PDY1 = 1.25$c reads 1.2.
    {
        std::string text = json_text(data + "/hmmwv/tire/HMMWV_Pac02Tire.tir");
        size_t b = text.find("\nPDY1 ");
        size_t e = text.find('\n', b + 1);
        text.replace(b + 1, e - b - 1, "PDY1 = 1.25$c");
        const std::string tir = std::string(argv[3]) + "/cut.tir";
        std::ofstream(tir, std::ios::binary) << text;
        std::ostringstream js;
        js << R"({"Name":"t","Type":"Tire","Template":"Pac02Tire","Mass":37.6,"Inertia":[3.84,6.69,3.84],)"
           << R"("TIR Specification File":")" << tir << R"(","Coefficient of Friction":0.8})";
        rapidjson::Document d;
        d.Parse(js.str().c_str());
        SetVehicleDataPath("");
        auto tire = chrono_types::make_shared<Probe02>(d);
        Stand stand(tire);
        put(10, "PDY1 = 1.25$c", "PDY1 loaded", tire->par().PDY1);
    }

    // 7, zero shifts: a copy of the HMMWV file without horizontal and vertical shifts, so that the
    // slips of the friction ellipse are exactly zero at standstill and at free rolling.
    {
        std::string text = json_text(data + "/hmmwv/tire/HMMWV_Pac02Tire.tir");
        int zeroed = 0;
        for (const char* key : {"PHX1", "PHX2", "PVX1", "PVX2", "PHY1", "PHY2", "PHY3", "PVY1", "PVY2", "PVY3", "PVY4"}) {
            size_t b = text.find(std::string("\n") + key);
            if (b == std::string::npos || (text[b + 1 + strlen(key)] != ' ' && text[b + 1 + strlen(key)] != '='))
                continue;
            size_t e = text.find('\n', b + 1);
            text.replace(b + 1, e - b - 1, std::string(key) + " = 0");
            ++zeroed;
        }
        put(7, "HMMWV without shifts", "shift parameters set to 0", zeroed);
        const std::string tir = std::string(argv[3]) + "/zero.tir";
        std::ofstream(tir, std::ios::binary) << text;
        std::ostringstream js;
        js << R"({"Name":"t","Type":"Tire","Template":"Pac02Tire","Mass":37.6,"Inertia":[3.84,6.69,3.84],)"
           << R"("TIR Specification File":")" << tir << R"(","Coefficient of Friction":0.8})";
        auto make = [&] {
            rapidjson::Document d;
            d.Parse(js.str().c_str());
            return chrono_types::make_shared<Probe02>(d);
        };
        {
            Stand stand(make());
            const double r0 = stand.tire->GetRadius();
            auto f = stand.go(r0 - 0.025, 0, 0, 0, 0, 0);
            put(7, "HMMWV without shifts", "standstill finite", finite(f));
            put(7, "HMMWV without shifts", "standstill Fx", f.force.x());
            put(7, "HMMWV without shifts", "standstill Mz", f.moment.z());
        }
        double r_eff;
        {
            Stand probe(make());
            const double r0 = probe.tire->GetRadius();
            probe.go(r0 - 0.025, 0, 3, 0, 0, 3 / r0);
            r_eff = probe.tire->GetRadius();
        }
        int hits = 0, nan_hits = 0;
        for (int k = -8; k <= 8; ++k) {
            double w = 3 / r_eff;
            for (int i = 0; i < std::abs(k); ++i)
                w = std::nextafter(w, k < 0 ? 0.0 : 1e9);
            Stand stand(make());
            const double r0 = stand.tire->GetRadius();
            auto f = stand.go(r0 - 0.025, 0, 3, 0, 0, w);
            if (3 - w * r_eff == 0) {
                ++hits;
                nan_hits += !finite(f);
            }
        }
        put(7, "HMMWV without shifts", "zero-slip spins", hits);
        put(7, "HMMWV without shifts", "of these with a non-finite force", nan_hits);
    }
    if (!csv)
        throw std::runtime_error("failed to write the probes");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$here" -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$root/src/chrono_vehicle/wheeled_vehicle/ChTire.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/defects.csv" "$data" "$(cd "$tmp" && pwd -W 2>/dev/null || pwd)"
