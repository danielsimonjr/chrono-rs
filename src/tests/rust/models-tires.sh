#!/usr/bin/env bash
# Usage: bash models-tires.sh BUILD OUT
# Reads the compiled tire classes of chrono_models/vehicle (HMMWV, Sedan and
# CityBus) and writes three files into OUT:
#  - models.tsv: the parameters of each class after Initialize, as the JSON keys
#    of its template (FialaTire, TMeasyTire, TMsimpleTire, Pac89Tire, Pac02Tire,
#    RigidTire). Columns: vehicle, class, key path ('|' between levels), kind
#    (s string, n number, v vector, t two-column table, flattened) and value.
#    Numbers have 17 significant digits. This is rust/src/models/tires.tsv.
#  - tires.csv: each handling class on the prescribed-state rig of
#    tire-handling-rig.h; the first column is the variant below.
#  - roundtrip.csv: per variant, the largest difference, relative to max(1, |value|),
#    between the sweep of the class and the sweep of the C++ JSON template built from the exported keys.
#    Zero means that the description reproduces the class exactly.
# Variants: 0 HMMWV_FialaTire, 1 HMMWV_TMeasyTire, 2 HMMWV_TMsimpleTire,
# 3 HMMWV_Pac89Tire, 4 HMMWV_Pac02Tire, 5 Sedan_TMeasyTire, 6 Sedan_TMsimpleTire,
# 7 Sedan_Pac02Tire, 8 CityBus_TMeasyTire, 9 CityBus_Pac02Tire. All on the left side.
# The program reads private members of the compiled objects, so it is built
# with -fno-access-control. The build needs Chrono_vehicle (CH_ENABLE_MODULE_VEHICLE);
# the model sources are compiled here, with CH_ENABLE_MODULE_VEHICLE_MODELS in the cache.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with the vehicle models}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-tires.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
#include "tire-handling-rig.h"

#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/tire/FialaTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac02Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac89Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/TMeasyTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/TMsimpleTire.h"
#include "chrono_models/vehicle/citybus/CityBus_Pac02Tire.h"
#include "chrono_models/vehicle/citybus/CityBus_RigidTire.h"
#include "chrono_models/vehicle/citybus/CityBus_TMeasyTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_FialaTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_Pac02Tire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_Pac89Tire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_RigidTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_TMeasyTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_TMsimpleTire.h"
#include "chrono_models/vehicle/sedan/Sedan_Pac02Tire.h"
#include "chrono_models/vehicle/sedan/Sedan_RigidTire.h"
#include "chrono_models/vehicle/sedan/Sedan_TMeasyTire.h"
#include "chrono_models/vehicle/sedan/Sedan_TMsimpleTire.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::string num(double x) {
    char b[32];
    std::snprintf(b, sizeof b, "%.17g", x);
    return b;
}

// One description: ordered rows of key path, kind and value text.
struct Doc {
    std::string vehicle, name;
    struct Row {
        std::vector<std::string> path;
        char kind;
        std::vector<double> v;
        std::string s;
    };
    std::vector<Row> rows;
    static std::vector<std::string> split(const std::string& p) {
        std::vector<std::string> parts;
        std::stringstream in(p);
        for (std::string s; std::getline(in, s, '|');)
            parts.push_back(s);
        return parts;
    }
    void s(const std::string& p, const std::string& x) { rows.push_back({split(p), 's', {}, x}); }
    void n(const std::string& p, double x) { rows.push_back({split(p), 'n', {x}, ""}); }
    void v(const std::string& p, std::vector<double> x) { rows.push_back({split(p), 'v', x, ""}); }
    void v3(const std::string& p, const ChVector3d& x) { v(p, {x.x(), x.y(), x.z()}); }
    void t(const std::string& p, const std::vector<std::pair<double, double>>& x) {
        std::vector<double> flat;
        for (auto& q : x) {
            flat.push_back(q.first);
            flat.push_back(q.second);
        }
        rows.push_back({split(p), 't', flat, ""});
    }
    void tsv(std::ostream& o) const {
        for (auto& r : rows) {
            o << vehicle << '\t' << name << '\t';
            for (size_t i = 0; i < r.path.size(); i++)
                o << (i ? "|" : "") << r.path[i];
            o << '\t' << r.kind << '\t';
            if (r.kind == 's')
                o << r.s;
            for (size_t i = 0; i < r.v.size(); i++)
                o << (i ? "," : "") << num(r.v[i]);
            o << '\n';
        }
    }
    // Nested JSON with objects in the order of their first key.
    std::string json() const { return object(0, 0, rows.size()); }
    std::string value(const Row& r) const {
        switch (r.kind) {
            case 's':
                return '"' + r.s + '"';
            case 'n':
                return num(r.v[0]);
            case 'v': {
                std::string s = "[";
                for (size_t i = 0; i < r.v.size(); i++)
                    s += (i ? "," : "") + num(r.v[i]);
                return s + "]";
            }
            default: {
                std::string s = "[";
                for (size_t i = 0; i < r.v.size(); i += 2)
                    s += (i ? ",[" : "[") + num(r.v[i]) + "," + num(r.v[i + 1]) + "]";
                return s + "]";
            }
        }
    }
    std::string object(size_t depth, size_t first, size_t last) const {
        std::string s = "{";
        std::vector<std::string> done;
        for (size_t i = first; i < last; i++) {
            const auto& key = rows[i].path[depth];
            if (std::find(done.begin(), done.end(), key) != done.end())
                continue;
            done.push_back(key);
            s += (done.size() > 1 ? "," : "") + ('"' + key + "\":");
            if (rows[i].path.size() == depth + 1) {
                s += value(rows[i]);
                continue;
            }
            // Rows of one object are contiguous by construction.
            size_t j = i;
            while (j < last && rows[j].path.size() > depth + 1 && rows[j].path[depth] == key)
                j++;
            s += object(depth + 1, i, j);
        }
        return s + "}";
    }
};

static void header(Doc& d, const std::string& vehicle, const std::string& name, const std::string& templ) {
    d.vehicle = vehicle;
    d.name = name;
    d.s("Name", name);
    d.s("Type", "Tire");
    d.s("Template", templ);
}

// Initialize a tire on a bare rim so that its Set*Params runs.
template <class T>
std::shared_ptr<T> initialized(std::shared_ptr<T> tire, std::shared_ptr<ChSystemNSC>& keep) {
    keep = chrono_types::make_shared<ChSystemNSC>();
    auto spindle = chrono_types::make_shared<ChSpindle>();
    keep->AddBody(spindle);
    auto rim = chrono_types::make_shared<rig::Rim>();
    rim->Initialize(nullptr, spindle, LEFT);
    tire->Initialize(rim);
    return tire;
}

static std::vector<std::pair<double, double>> points(const ChFunctionInterp& f) {
    std::vector<std::pair<double, double>> p;
    for (auto& [x, y] : f.GetTable())
        p.push_back({x, y});
    return p;
}

// Fiala: the curve and its extrapolation slope come from the HMMWV class. The
// template extrapolates with the slope of the last segment, so the class slope
// becomes one more point 0.05 m past the table.
static Doc fiala(const std::string& vehicle, const std::string& name, hmmwv::HMMWV_FialaTire& t) {
    Doc d;
    header(d, vehicle, name, "FialaTire");
    d.n("Mass", t.GetTireMass());
    d.v3("Inertia", t.GetTireInertia());
    d.n("Coefficient of Friction", t.m_mu_0);
    auto curve = points(t.m_vert_map);
    curve.push_back({t.m_max_depth + 0.05, t.m_max_val + t.m_slope * 0.05});
    const std::string p = "Fiala Parameters|";
    d.n(p + "Unloaded Radius", t.m_unloaded_radius);
    d.n(p + "Width", t.m_width);
    d.n(p + "Vertical Damping", t.GetNormalDampingForce(0, 1));
    // Unused while the curve is present; the slope of its first segment.
    d.n(p + "Vertical Stiffness", curve[1].second / curve[1].first);
    d.t(p + "Vertical Curve Data", curve);
    d.n(p + "Rolling Resistance", t.m_rolling_resistance);
    d.n(p + "CSLIP", t.m_c_slip);
    d.n(p + "CALPHA", t.m_c_alpha);
    d.n(p + "UMIN", t.m_u_min);
    d.n(p + "UMAX", t.m_u_max);
    return d;
}

// TMeasy with full parameters. Every model class uses a linear spring (m_d2 = 0).
static Doc tmeasy(const std::string& vehicle, const std::string& name, ChTMeasyTire& t) {
    if (t.m_d2 != 0)
        throw std::runtime_error(name + ": quadratic TMeasy spring");
    Doc d;
    header(d, vehicle, name, "TMeasyTire");
    d.n("Design|Mass [kg]", t.GetTireMass());
    d.v3("Design|Inertia [kg.m2]", t.GetTireInertia());
    d.n("Design|Unloaded Radius [m]", t.m_unloaded_radius);
    d.n("Design|Rim Radius [m]", t.m_rim_radius);
    d.n("Design|Width [m]", t.m_width);
    const auto& m = t.m_par;
    std::string p = "Parameters|Vertical|";
    d.n(p + "Nominal Vertical Force [N]", m.pn);
    d.n(p + "Maximum Vertical Force [N]", m.pn_max);
    d.n(p + "Vertical Tire Stiffness [N/m]", t.m_d1);
    d.n(p + "Tire Vertical Damping [Ns/m]", m.dz);
    d.n(p + "Tire Bottoming Radius [m]", t.m_bottom_radius);
    d.n(p + "Tire Bottoming Stiffness [N/m]", t.m_bottom_stiffness);
    p = "Parameters|Longitudinal|";
    d.v(p + "Initial Slopes dFx/dsx [N]", {m.dfx0_pn, m.dfx0_p2n});
    d.v(p + "Maximum Fx Load [N]", {m.fxm_pn, m.fxm_p2n});
    d.v(p + "Sliding Fx Load [N]", {m.fxs_pn, m.fxs_p2n});
    d.v(p + "Slip sx at Maximum Fx", {m.sxm_pn, m.sxm_p2n});
    d.v(p + "Slip sx where sliding begins", {m.sxs_pn, m.sxs_p2n});
    p = "Parameters|Lateral|";
    d.v(p + "Initial Slopes dFy/dsy [N]", {m.dfy0_pn, m.dfy0_p2n});
    d.v(p + "Maximum Fy Load [N]", {m.fym_pn, m.fym_p2n});
    d.v(p + "Sliding Fy Load [N]", {m.fys_pn, m.fys_p2n});
    d.v(p + "Slip sy at Maximum Fy", {m.sym_pn, m.sym_p2n});
    d.v(p + "Slip sy where sliding begins", {m.sys_pn, m.sys_p2n});
    p = "Parameters|Aligning|";
    d.v(p + "Normalized Trail at Zero Slip sy", {m.nL0_pn, m.nL0_p2n});
    d.v(p + "Slip sy where Trail Changes Sign", {m.sq0_pn, m.sq0_p2n});
    d.v(p + "Slip sy where Trail Tends to Zero", {m.sqe_pn, m.sqe_p2n});
    d.n("Coefficient of Friction", m.mu_0);
    d.n("Rolling Resistance Coefficient", t.m_rolling_resistance);
    return d;
}

static Doc tmsimple(const std::string& vehicle, const std::string& name, ChTMsimpleTire& t) {
    if (t.m_d2 != 0)
        throw std::runtime_error(name + ": quadratic TMsimple spring");
    Doc d;
    header(d, vehicle, name, "TMsimpleTire");
    d.n("Design|Mass [kg]", t.GetTireMass());
    d.v3("Design|Inertia [kg.m2]", t.GetTireInertia());
    d.n("Design|Unloaded Radius [m]", t.m_unloaded_radius);
    d.n("Design|Rim Radius [m]", t.m_rim_radius);
    d.n("Design|Width [m]", t.m_width);
    const auto& m = t.m_par;
    std::string p = "Parameters|Vertical|";
    d.n(p + "Nominal Vertical Force [N]", m.pn);
    d.n(p + "Maximum Vertical Force [N]", m.pn_max);
    d.n(p + "Vertical Tire Stiffness [N/m]", t.m_d1);
    d.n(p + "Vertical Tire Damping [Ns/m]", m.dz);
    d.n(p + "Tire Bottoming Radius [m]", t.m_bottom_radius);
    d.n(p + "Tire Bottoming Stiffness [N/m]", t.m_bottom_stiffness);
    p = "Parameters|Longitudinal|";
    d.v(p + "Initial Slopes dFx/dsx [N]", {m.dfx0_pn, m.dfx0_p2n});
    d.v(p + "Maximum Fx Load [N]", {m.fxm_pn, m.fxm_p2n});
    d.v(p + "Sliding Fx Load [N]", {m.fxs_pn, m.fxs_p2n});
    p = "Parameters|Lateral|";
    d.v(p + "Initial Slopes dFy/dsy [N]", {m.dfy0_pn, m.dfy0_p2n});
    d.v(p + "Maximum Fy Load [N]", {m.fym_pn, m.fym_p2n});
    d.v(p + "Sliding Fy Load [N]", {m.fys_pn, m.fys_p2n});
    d.n("Coefficient of Friction", m.mu_0);
    d.n("Rolling Resistance Coefficient", t.m_rolling_resistance);
    return d;
}

static Doc pac89(const std::string& vehicle, const std::string& name, hmmwv::HMMWV_Pac89Tire& t) {
    Doc d;
    header(d, vehicle, name, "Pac89Tire");
    d.n("Mass", t.GetTireMass());
    d.v3("Inertia", t.GetTireInertia());
    d.n("Coefficient of Friction", t.m_mu0);
    auto curve = points(t.m_vert_map);
    std::string p = "Design Parameters|";
    d.n(p + "Unloaded Radius", t.m_unloaded_radius);
    d.n(p + "Width", t.m_width);
    d.n(p + "Lateral Stiffness", t.m_lateral_stiffness);
    // Unused while the curve is present; the slope of its first segment.
    d.n(p + "Vertical Stiffness", curve[1].second / curve[1].first);
    d.t(p + "Vertical Curve Data", curve);
    d.n(p + "Vertical Damping", t.GetNormalDampingForce(0, 1));
    d.n(p + "Rolling Resistance", t.m_rolling_resistance);
    const auto& c = t.m_PacCoeff;
    const double a[] = {c.A0, c.A1, c.A2, c.A3, c.A4, c.A5, c.A6, c.A7, c.A8, c.A9, c.A10, c.A11, c.A12, c.A13};
    const double b[] = {c.B0, c.B1, c.B2, c.B3, c.B4, c.B5, c.B6, c.B7, c.B8, c.B9, c.B10};
    const double cc[] = {c.C0,  c.C1,  c.C2,  c.C3,  c.C4,  c.C5,  c.C6,  c.C7,  c.C8,
                         c.C9,  c.C10, c.C11, c.C12, c.C13, c.C14, c.C15, c.C16, c.C17};
    for (int i = 0; i < 14; i++)
        d.n("Lateral Coefficients|a" + std::to_string(i), a[i]);
    for (int i = 0; i < 11; i++)
        d.n("Longitudinal Coefficients|b" + std::to_string(i), b[i]);
    for (int i = 0; i < 18; i++)
        d.n("Aligning Coefficients|c" + std::to_string(i), cc[i]);
    return d;
}

// The Pac02 classes load a TIR file of data/vehicle; so does the description.
static Doc pac02(const std::string& vehicle, const std::string& name, ChPac02Tire& t, const std::string& tir) {
    Doc d;
    header(d, vehicle, name, "Pac02Tire");
    d.n("Mass", t.GetTireMass());
    d.v3("Inertia", t.GetTireInertia());
    d.n("Coefficient of Friction", t.m_mu0);
    d.s("TIR Specification File", tir);
    return d;
}

static Doc rigid(const std::string& vehicle, const std::string& name, ChRigidTire& t) {
    Doc d;
    header(d, vehicle, name, "RigidTire");
    d.n("Radius", t.GetRadius());
    d.n("Width", t.GetWidth());
    d.n("Mass", t.GetTireMass());
    d.v3("Inertia", t.GetTireInertia());
    t.CreateContactMaterial(ChContactMethod::SMC);
    auto m = std::dynamic_pointer_cast<ChContactMaterialSMC>(t.m_material);
    d.n("Contact Material|Coefficient of Friction", m->GetStaticFriction());
    d.n("Contact Material|Coefficient of Restitution", m->GetRestitution());
    d.n("Contact Material|Properties|Young Modulus", m->GetYoungModulus());
    d.n("Contact Material|Properties|Poisson Ratio", m->GetPoissonRatio());
    d.n("Contact Material|Coefficients|Normal Stiffness", m->GetKn());
    d.n("Contact Material|Coefficients|Normal Damping", m->GetGn());
    d.n("Contact Material|Coefficients|Tangential Stiffness", m->GetKt());
    d.n("Contact Material|Coefficients|Tangential Damping", m->GetGt());
    return d;
}

// Sweep of one tire into text, with the bristles and internal slips the rig records.
template <class T>
std::string sweep(int variant, std::shared_ptr<T> tire) {
    std::ostringstream o;
    o << std::setprecision(17);
    auto bristles = [&] {
        ChVector2d v(0, 0);
        tire->GetInternalStates(v);
        return v;
    };
    auto internal = [&] {
        return std::array<double, 2>{tire->GetLongitudinalSlip_internal(), tire->GetSlipAngle_internal()};
    };
    rig::run(o, variant, tire, LEFT, bristles, internal);
    return o.str();
}

static double difference(const std::string& a, const std::string& b) {
    std::istringstream x(a), y(b);
    double worst = 0;
    std::string p, q;
    while (std::getline(x, p, ',') && std::getline(y, q, ','))
        worst = std::max(worst, std::abs(std::stod(p) - std::stod(q)) / std::max(1.0, std::abs(std::stod(q))));
    return (x.good() || y.good()) ? 1e300 : worst;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    SetVehicleDataPath(std::string(argv[2]) + "/");
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/tires.csv"), trip(dir + "/roundtrip.csv");
    trip << std::setprecision(17);
    int variant = 0;
    // Run the class, then the template built from the exported description.
    auto both = [&](const Doc& d, auto cls, auto build) {
        d.tsv(table);
        const std::string a = sweep(variant, cls);
        std::ofstream(dir + "/doc.json") << d.json();
        const std::string b = sweep(variant, build(dir + "/doc.json"));
        csv << a;
        trip << variant << ',' << d.vehicle << ',' << d.name << ',' << difference(a, b) << '\n';
        variant++;
    };
    std::shared_ptr<ChSystemNSC> keep;
    using std::make_shared;
    auto json = [](auto tag) {
        return [](const std::string& f) { return make_shared<typename decltype(tag)::type>(f); };
    };
    struct FialaT { using type = FialaTire; };
    struct TMeasyT { using type = TMeasyTire; };
    struct TMsimpleT { using type = TMsimpleTire; };
    struct Pac89T { using type = Pac89Tire; };
    struct Pac02T { using type = Pac02Tire; };
    {
        auto t = initialized(make_shared<hmmwv::HMMWV_FialaTire>("tire"), keep);
        both(fiala("hmmwv", "HMMWV_FialaTire", *t), make_shared<hmmwv::HMMWV_FialaTire>("tire"), json(FialaT{}));
    }
    {
        auto t = initialized(make_shared<hmmwv::HMMWV_TMeasyTire>("tire"), keep);
        both(tmeasy("hmmwv", "HMMWV_TMeasyTire", *t), make_shared<hmmwv::HMMWV_TMeasyTire>("tire"), json(TMeasyT{}));
    }
    {
        auto t = initialized(make_shared<hmmwv::HMMWV_TMsimpleTire>("tire"), keep);
        both(tmsimple("hmmwv", "HMMWV_TMsimpleTire", *t), make_shared<hmmwv::HMMWV_TMsimpleTire>("tire"),
             json(TMsimpleT{}));
    }
    {
        auto t = initialized(make_shared<hmmwv::HMMWV_Pac89Tire>("tire"), keep);
        both(pac89("hmmwv", "HMMWV_Pac89Tire", *t), make_shared<hmmwv::HMMWV_Pac89Tire>("tire"), json(Pac89T{}));
    }
    {
        auto t = initialized(make_shared<hmmwv::HMMWV_Pac02Tire>("tire"), keep);
        both(pac02("hmmwv", "HMMWV_Pac02Tire", *t, "hmmwv/tire/HMMWV_Pac02Tire.tir"),
             make_shared<hmmwv::HMMWV_Pac02Tire>("tire"), json(Pac02T{}));
    }
    {
        auto t = initialized(make_shared<sedan::Sedan_TMeasyTire>("tire"), keep);
        both(tmeasy("sedan", "Sedan_TMeasyTire", *t), make_shared<sedan::Sedan_TMeasyTire>("tire"), json(TMeasyT{}));
    }
    {
        auto t = initialized(make_shared<sedan::Sedan_TMsimpleTire>("tire"), keep);
        both(tmsimple("sedan", "Sedan_TMsimpleTire", *t), make_shared<sedan::Sedan_TMsimpleTire>("tire"),
             json(TMsimpleT{}));
    }
    {
        auto t = initialized(make_shared<sedan::Sedan_Pac02Tire>("tire"), keep);
        both(pac02("sedan", "Sedan_Pac02Tire", *t, "sedan/tire/Sedan_Pac02Tire.tir"),
             make_shared<sedan::Sedan_Pac02Tire>("tire"), json(Pac02T{}));
    }
    {
        auto t = initialized(make_shared<citybus::CityBus_TMeasyTire>("tire"), keep);
        both(tmeasy("citybus", "CityBus_TMeasyTire", *t), make_shared<citybus::CityBus_TMeasyTire>("tire"),
             json(TMeasyT{}));
    }
    {
        auto t = initialized(make_shared<citybus::CityBus_Pac02Tire>("tire"), keep);
        both(pac02("citybus", "CityBus_Pac02Tire", *t, "citybus/tire/CityBus_Pac02Tire.tir"),
             make_shared<citybus::CityBus_Pac02Tire>("tire"), json(Pac02T{}));
    }
    // Rigid tires have no force law of their own: parameters only.
    rigid("hmmwv", "HMMWV_RigidTire", *make_shared<hmmwv::HMMWV_RigidTire>("tire")).tsv(table);
    rigid("sedan", "Sedan_RigidTire", *make_shared<sedan::Sedan_RigidTire>("tire")).tsv(table);
    rigid("citybus", "CityBus_RigidTire", *make_shared<citybus::CityBus_RigidTire>("tire")).tsv(table);
    std::remove((dir + "/doc.json").c_str());
    if (!table || !csv || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
# The model classes are compiled from source; the build needs Chrono_vehicle only.
models="$root/src/chrono_models/vehicle"
sources=()
for class in hmmwv/tire/HMMWV_{Fiala,TMeasy,TMsimple,Pac89,Pac02,Rigid}Tire \
    sedan/Sedan_{TMeasy,TMsimple,Pac02,Rigid}Tire citybus/CityBus_{TMeasy,Pac02,Rigid}Tire; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "$root/data/vehicle"
