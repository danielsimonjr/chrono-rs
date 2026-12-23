#!/usr/bin/env bash
# Usage: bash models-tires.sh BUILD OUT
# Reads the compiled tire classes of chrono_models/vehicle (ARTcar, BMW E90,
# CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee and Sedan, then
# Duro, Kraz, MTV and Unimog U401) and
# writes six files into OUT:
#  - models.tsv: the parameters of each class after Initialize, as the JSON keys
#    of its template (FialaTire, TMeasyTire, TMsimpleTire, Pac89Tire, Pac02Tire,
#    RigidTire). Columns: vehicle, class, key path ('|' between levels), kind
#    (s string, n number, v vector, t two-column table, flattened) and value.
#    Numbers have 17 significant digits. This is
#    rust/src/vehicle_models/tires.tsv.
#  - tires.csv: each handling class on the prescribed-state rig of
#    tire-handling-rig.h; the first column is the variant below.
#  - deep.csv: the same columns for the rows of rig::deep, which go past the vertical
#    curves of the classes and onto the bottoming springs.
#  - right.csv: the columns and rows of tires.csv for the Pac02 classes mounted on the right
#    side, where the coefficients measured on the left side are mirrored.
#  - mount.csv: each class mounted with a rim of 1 kg and 1 kg.m2 on a spindle of 10 kg
#    and 1 kg.m2. Columns: variant, spindle mass [kg] and inertia XX, YY, ZZ [kg.m2], tire
#    radius and width [m]. Rigid tires add their SMC material: friction, restitution, Young
#    modulus [Pa], Poisson ratio, normal and tangential stiffness, normal and tangential
#    damping, and the friction and restitution of their NSC material. Others have zeros.
#  - roundtrip.csv: per variant, the largest difference, relative to max(1, |value|),
#    between the rows of the class and the rows of the C++ JSON template built from the exported keys.
#    Zero means that the description reproduces the class exactly.
# Variants count the classes from 0 in the order of main: the handling tires,
# then the rigid tires, each in alphabetical order of the folder, then the
# handling and rigid tires of the Duro, Kraz, MTV and Unimog U401 models, and
# then a block of the MAN, mrole and UAZBUS tires in the same order. On the left
# side, except right.csv. Only mount.csv has rows of the rigid tires.
# FEDA_Pac02Tire is left out. With the 40 psi TIR file of the class default
# (0 Pa) and with the 60 psi file that FEDA sets, the combined slip of
# ChPac02Tire.cpp:262-269 divides 0 by 0 at zero slip and gives NaN forces in
# 16 standstill rows of the sweep (steps 7 to 21 and 61). The C++ rig steps
# through them; the port refuses to report or step a non-finite wrench, and
# its first row after them differs (Fy 350 against 330.568 N at step 22).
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
#include "models-doc.h"

#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/tire/FialaTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac02Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac89Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/RigidTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/TMeasyTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/TMsimpleTire.h"
#include "chrono_models/vehicle/artcar/ARTcar_RigidTire.h"
#include "chrono_models/vehicle/artcar/ARTcar_TMeasyTire.h"
#include "chrono_models/vehicle/bmw/BMW_E90_TMeasyTireFront.h"
#include "chrono_models/vehicle/bmw/BMW_E90_TMeasyTireRear.h"
#include "chrono_models/vehicle/bmw/BMW_E90_TMsimpleTireFront.h"
#include "chrono_models/vehicle/bmw/BMW_E90_TMsimpleTireRear.h"
#include "chrono_models/vehicle/citybus/CityBus_Pac02Tire.h"
#include "chrono_models/vehicle/citybus/CityBus_RigidTire.h"
#include "chrono_models/vehicle/citybus/CityBus_TMeasyTire.h"
#include "chrono_models/vehicle/feda/FEDA_RigidTire.h"
#include "chrono_models/vehicle/feda/FEDA_TMeasyTire.h"
#include "chrono_models/vehicle/feda/FEDA_TMsimpleTire.h"
#include "chrono_models/vehicle/gator/Gator_RigidTire.h"
#include "chrono_models/vehicle/gator/Gator_TMeasyTire.h"
#include "chrono_models/vehicle/gclass/G500_RigidTire.h"
#include "chrono_models/vehicle/gclass/G500_TMeasyTire.h"
#include "chrono_models/vehicle/generic/tire/Generic_FialaTire.h"
#include "chrono_models/vehicle/generic/tire/Generic_Pac02Tire.h"
#include "chrono_models/vehicle/generic/tire/Generic_Pac89Tire.h"
#include "chrono_models/vehicle/generic/tire/Generic_RigidMeshTire.h"
#include "chrono_models/vehicle/generic/tire/Generic_RigidTire.h"
#include "chrono_models/vehicle/generic/tire/Generic_TMeasyTire.h"
#include "chrono_models/vehicle/generic/tire/Generic_TMsimpleTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_FialaTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_Pac02Tire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_Pac89Tire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_RigidTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_TMeasyTire.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_TMsimpleTire.h"
#include "chrono_models/vehicle/jeep/Cherokee_RigidTire.h"
#include "chrono_models/vehicle/jeep/Cherokee_TMeasyTire.h"
#include "chrono_models/vehicle/sedan/Sedan_Pac02Tire.h"
#include "chrono_models/vehicle/sedan/Sedan_RigidTire.h"
#include "chrono_models/vehicle/sedan/Sedan_TMeasyTire.h"
#include "chrono_models/vehicle/sedan/Sedan_TMsimpleTire.h"
#include "chrono_models/vehicle/duro/Duro_RigidTire.h"
#include "chrono_models/vehicle/duro/Duro_TMeasyTire.h"
#include "chrono_models/vehicle/duro/Duro_TMsimpleTire.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Tire.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Tire.h"
#include "chrono_models/vehicle/mtv/FMTV_RigidTire.h"
#include "chrono_models/vehicle/mtv/FMTV_TMeasyTire.h"
#include "chrono_models/vehicle/unimog/U401_FialaTire.h"
#include "chrono_models/vehicle/unimog/U401_RigidTire.h"
#include "chrono_models/vehicle/unimog/U401_TMeasyTire.h"
#include "chrono_models/vehicle/unimog/U401_TMsimpleTire.h"
#include "chrono_models/vehicle/man/tire/MAN_RigidTire.h"
#include "chrono_models/vehicle/man/tire/MAN_TMeasyTire.h"
#include "chrono_models/vehicle/man/tire/MAN_TMsimpleTire.h"
#include "chrono_models/vehicle/mrole/mrole_RigidTire.h"
#include "chrono_models/vehicle/mrole/mrole_TMeasyTire.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Pac02Tire.h"
#include "chrono_models/vehicle/uaz/UAZBUS_RigidTire.h"
#include "chrono_models/vehicle/uaz/UAZBUS_TMeasyTire.h"

using namespace chrono;
using namespace chrono::vehicle;

using modeldoc::Doc;

template <class T>
struct Tag {
    using type = T;
};

static void header(Doc& d, const std::string& vehicle, const std::string& name, const std::string& templ) {
    modeldoc::header(d, vehicle, name, "Tire", templ);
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

// Fiala: the curve and its extrapolation slope come from the class (HMMWV or
// Generic). The template extrapolates with the slope of the last segment, so
// the class slope becomes one more point 0.05 m past the table.
template <class T>
static Doc fiala(const std::string& vehicle, const std::string& name, T& t) {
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

// The vertical spring: a linear rate, or for a quadratic spring fitted from a
// curve (FEDA) ten points of the fitted parabola at 0.01 to 0.1 m, which the
// template fits again.
template <class T>
static void vertical_spring(Doc& d, const std::string& p, const std::string& key, T& t) {
    if (t.m_d2 == 0) {
        d.n(p + key, t.m_d1);
        return;
    }
    std::vector<std::pair<double, double>> curve;
    for (int k = 1; k <= 10; k++) {
        const double z = 0.01 * k;
        curve.push_back({z, t.m_d1 * z + t.m_d2 * z * z});
    }
    d.t(p + "Tire Spring Curve Data", curve);
}

// TMeasy with full parameters.
static Doc tmeasy(const std::string& vehicle, const std::string& name, ChTMeasyTire& t) {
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
    vertical_spring(d, p, "Vertical Tire Stiffness [N/m]", t);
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
    vertical_spring(d, p, "Vertical Tire Stiffness [N/m]", t);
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

template <class T>
static Doc pac89(const std::string& vehicle, const std::string& name, T& t) {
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

// One row of mount.csv.
static std::string mount(int variant, std::shared_ptr<ChTire> tire) {
    ChSystemSMC sys;
    auto spindle = chrono_types::make_shared<ChSpindle>();
    spindle->SetMass(10);
    spindle->SetInertiaXX({1, 1, 1});
    sys.AddBody(spindle);
    auto rim = chrono_types::make_shared<rig::Rim>();
    rim->Initialize(nullptr, spindle, LEFT);
    tire->Initialize(rim);
    const ChVector3d i = spindle->GetInertiaXX();
    std::vector<double> v{spindle->GetMass(), i.x(), i.y(), i.z(), tire->GetRadius(), tire->GetWidth()};
    if (auto rigid = std::dynamic_pointer_cast<ChRigidTire>(tire)) {
        auto s = std::dynamic_pointer_cast<ChContactMaterialSMC>(rigid->m_material);
        for (double x : {s->GetStaticFriction(), s->GetRestitution(), s->GetYoungModulus(), s->GetPoissonRatio(),
                         s->GetKn(), s->GetKt(), s->GetGn(), s->GetGt()})
            v.push_back(x);
        rigid->CreateContactMaterial(ChContactMethod::NSC);
        auto n = std::dynamic_pointer_cast<ChContactMaterialNSC>(rigid->m_material);
        v.push_back(n->GetStaticFriction());
        v.push_back(n->GetRestitution());
    }
    v.resize(16, 0.0);
    std::ostringstream o;
    o << std::setprecision(17) << variant;
    for (double x : v)
        o << ',' << x;
    o << '\n';
    return o.str();
}

// Rows of one tire as text, with the bristles and internal slips the rig records.
template <class T>
std::string sweep(int variant, std::shared_ptr<T> tire, std::vector<rig::Row> (*rows)(double), VehicleSide side) {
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
    rig::run(o, variant, tire, side, bristles, internal, rows);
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
    std::ofstream deep(dir + "/deep.csv"), right(dir + "/right.csv"), mounts(dir + "/mount.csv");
    trip << std::setprecision(17);
    int variant = 0;
    // Run the class, then the template built from the exported description.
    auto both = [&](const Doc& d, auto cls, auto build) {
        using Class = typename decltype(cls)::element_type;
        const std::string file = dir + "/doc.json";
        d.tsv(table);
        std::ofstream(file) << d.json();
        const std::string a = mount(variant, cls), b = mount(variant, build(file));
        double worst = difference(a, b);
        mounts << a;
        if constexpr (!std::is_base_of_v<ChRigidTire, Class>) {
            auto run = [&](std::ostream& out, std::vector<rig::Row> (*rows)(double), VehicleSide side) {
                const std::string c = sweep(variant, std::make_shared<Class>("tire"), rows, side);
                worst = std::max(worst, difference(c, sweep(variant, build(file), rows, side)));
                out << c;
            };
            run(csv, rig::sweep, LEFT);
            run(deep, rig::deep, LEFT);
            if constexpr (std::is_base_of_v<ChPac02Tire, Class>)
                run(right, rig::sweep, RIGHT);
        }
        trip << variant++ << ',' << d.vehicle << ',' << d.name << ',' << worst << '\n';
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
    struct RigidT { using type = RigidTire; };
    // A new object of a tagged class.
    auto mk = [](auto tag) { return make_shared<typename decltype(tag)::type>("tire"); };
    // One handling class: its description from an initialized object, then
    // the runs of a second object and of the template.
    auto fia = [&](const std::string& v, const std::string& n, auto tag) {
        both(fiala(v, n, *initialized(mk(tag), keep)), mk(tag), json(FialaT{}));
    };
    auto tme = [&](const std::string& v, const std::string& n, auto tag) {
        both(tmeasy(v, n, *initialized(mk(tag), keep)), mk(tag), json(TMeasyT{}));
    };
    auto tms = [&](const std::string& v, const std::string& n, auto tag) {
        both(tmsimple(v, n, *initialized(mk(tag), keep)), mk(tag), json(TMsimpleT{}));
    };
    auto p89 = [&](const std::string& v, const std::string& n, auto tag) {
        both(pac89(v, n, *initialized(mk(tag), keep)), mk(tag), json(Pac89T{}));
    };
    auto p02 = [&](const std::string& v, const std::string& n, auto tag, const std::string& tir) {
        both(pac02(v, n, *initialized(mk(tag), keep), tir), mk(tag), json(Pac02T{}));
    };
    tme("artcar", "ARTcar_TMeasyTire", Tag<artcar::ARTcar_TMeasyTire>{});
    tme("bmw", "BMW_E90_TMeasyTireFront", Tag<bmw::BMW_E90_TMeasyTireFront>{});
    tme("bmw", "BMW_E90_TMeasyTireRear", Tag<bmw::BMW_E90_TMeasyTireRear>{});
    tms("bmw", "BMW_E90_TMsimpleTireFront", Tag<bmw::BMW_E90_TMsimpleTireFront>{});
    tms("bmw", "BMW_E90_TMsimpleTireRear", Tag<bmw::BMW_E90_TMsimpleTireRear>{});
    tme("citybus", "CityBus_TMeasyTire", Tag<citybus::CityBus_TMeasyTire>{});
    p02("citybus", "CityBus_Pac02Tire", Tag<citybus::CityBus_Pac02Tire>{}, "citybus/tire/CityBus_Pac02Tire.tir");
    tme("feda", "FEDA_TMeasyTire", Tag<feda::FEDA_TMeasyTire>{});
    tms("feda", "FEDA_TMsimpleTire", Tag<feda::FEDA_TMsimpleTire>{});
    tme("gator", "Gator_TMeasyTire_Front", Tag<gator::Gator_TMeasyTire_Front>{});
    tme("gator", "Gator_TMeasyTire_Rear", Tag<gator::Gator_TMeasyTire_Rear>{});
    tme("gclass", "G500_TMeasyTireFront", Tag<gclass::G500_TMeasyTireFront>{});
    tme("gclass", "G500_TMeasyTireRear", Tag<gclass::G500_TMeasyTireRear>{});
    fia("generic", "Generic_FialaTire", Tag<generic::Generic_FialaTire>{});
    tme("generic", "Generic_TMeasyTire", Tag<generic::Generic_TMeasyTire>{});
    tms("generic", "Generic_TMsimpleTire", Tag<generic::Generic_TMsimpleTire>{});
    p89("generic", "Generic_Pac89Tire", Tag<generic::Generic_Pac89Tire>{});
    p02("generic", "Generic_Pac02Tire", Tag<generic::Generic_Pac02Tire>{}, "generic/tire/Generic_Pac02Tire.tir");
    fia("hmmwv", "HMMWV_FialaTire", Tag<hmmwv::HMMWV_FialaTire>{});
    tme("hmmwv", "HMMWV_TMeasyTire", Tag<hmmwv::HMMWV_TMeasyTire>{});
    tms("hmmwv", "HMMWV_TMsimpleTire", Tag<hmmwv::HMMWV_TMsimpleTire>{});
    p89("hmmwv", "HMMWV_Pac89Tire", Tag<hmmwv::HMMWV_Pac89Tire>{});
    p02("hmmwv", "HMMWV_Pac02Tire", Tag<hmmwv::HMMWV_Pac02Tire>{}, "hmmwv/tire/HMMWV_Pac02Tire.tir");
    tme("jeep", "Cherokee_TMeasyTire", Tag<jeep::Cherokee_TMeasyTire>{});
    tme("sedan", "Sedan_TMeasyTire", Tag<sedan::Sedan_TMeasyTire>{});
    tms("sedan", "Sedan_TMsimpleTire", Tag<sedan::Sedan_TMsimpleTire>{});
    p02("sedan", "Sedan_Pac02Tire", Tag<sedan::Sedan_Pac02Tire>{}, "sedan/tire/Sedan_Pac02Tire.tir");
    // Rigid tires have no force law of their own: the mounted values only.
    auto stiff = [&](const std::string& vehicle, const std::string& name, auto tag) {
        both(rigid(vehicle, name, *mk(tag)), mk(tag), json(RigidT{}));
    };
    stiff("artcar", "ARTcar_RigidTire", Tag<artcar::ARTcar_RigidTire>{});
    stiff("citybus", "CityBus_RigidTire", Tag<citybus::CityBus_RigidTire>{});
    stiff("feda", "FEDA_RigidTire", Tag<feda::FEDA_RigidTire>{});
    stiff("gator", "Gator_RigidTire_Front", Tag<gator::Gator_RigidTire_Front>{});
    stiff("gator", "Gator_RigidTire_Rear", Tag<gator::Gator_RigidTire_Rear>{});
    stiff("gclass", "G500_RigidTire", Tag<gclass::G500_RigidTire>{});
    stiff("generic", "Generic_RigidTire", Tag<generic::Generic_RigidTire>{});
    stiff("generic", "Generic_RigidMeshTire", Tag<generic::Generic_RigidMeshTire>{});
    stiff("hmmwv", "HMMWV_RigidTire", Tag<hmmwv::HMMWV_RigidTire>{});
    stiff("jeep", "Cherokee_RigidTire", Tag<jeep::Cherokee_RigidTire>{});
    stiff("sedan", "Sedan_RigidTire", Tag<sedan::Sedan_RigidTire>{});
    // Duro, Kraz, MTV and Unimog U401, after the classes above: handling, then rigid tires.
    tme("duro", "Duro_TMeasyTire", Tag<duro::Duro_TMeasyTire>{});
    tms("duro", "Duro_TMsimpleTire", Tag<duro::Duro_TMsimpleTire>{});
    tme("kraz", "Kraz_tractor_Tire", Tag<kraz::Kraz_tractor_Tire>{});
    tme("kraz", "Kraz_trailer_Tire", Tag<kraz::Kraz_trailer_Tire>{});
    tme("mtv", "FMTV_TMeasyTire", Tag<fmtv::FMTV_TMeasyTire>{});
    fia("unimog", "U401_FialaTire", Tag<unimog::U401_FialaTire>{});
    tme("unimog", "U401_TMeasyTire", Tag<unimog::U401_TMeasyTire>{});
    tms("unimog", "U401_TMsimpleTire", Tag<unimog::U401_TMsimpleTire>{});
    stiff("duro", "Duro_RigidTire", Tag<duro::Duro_RigidTire>{});
    stiff("mtv", "FMTV_RigidTire", Tag<fmtv::FMTV_RigidTire>{});
    stiff("unimog", "U401_RigidTire", Tag<unimog::U401_RigidTire>{});
    // Block of the MAN, mrole and UAZBUS tires: handling tires, then rigid tires.
    tme("man", "MAN_TMeasyTire", Tag<man::MAN_TMeasyTire>{});
    tms("man", "MAN_TMsimpleTire", Tag<man::MAN_TMsimpleTire>{});
    tme("mrole", "mrole_TMeasyTire", Tag<mrole::mrole_TMeasyTire>{});
    tme("mrole", "mrole_TMeasyTireSoil", Tag<mrole::mrole_TMeasyTireSoil>{});
    tme("mrole", "mrole_TMeasyTireSand", Tag<mrole::mrole_TMeasyTireSand>{});
    tme("uaz", "UAZBUS_TMeasyTireFront", Tag<uaz::UAZBUS_TMeasyTireFront>{});
    tme("uaz", "UAZBUS_TMeasyTireRear", Tag<uaz::UAZBUS_TMeasyTireRear>{});
    p02("uaz", "UAZBUS_Pac02Tire", Tag<uaz::UAZBUS_Pac02Tire>{}, "uaz/tire/UAZBUS_Pac02Tire.tir");
    stiff("man", "MAN_RigidTire", Tag<man::MAN_RigidTire>{});
    stiff("mrole", "mrole_RigidTire", Tag<mrole::mrole_RigidTire>{});
    stiff("uaz", "UAZBUS_RigidTire", Tag<uaz::UAZBUS_RigidTire>{});
    std::remove((dir + "/doc.json").c_str());
    if (!table || !csv || !trip || !deep || !right || !mounts)
        throw std::runtime_error("failed to write the outputs");
}
CPP
# The model classes are compiled from source; the build needs Chrono_vehicle only.
models="$root/src/chrono_models/vehicle"
sources=()
for class in artcar/ARTcar_{TMeasy,Rigid}Tire bmw/BMW_E90_{TMeasyTireFront,TMeasyTireRear,TMsimpleTireFront,TMsimpleTireRear} \
    citybus/CityBus_{TMeasy,Pac02,Rigid}Tire feda/FEDA_{TMeasy,TMsimple,Rigid}Tire gator/Gator_{TMeasy,Rigid}Tire \
    gclass/G500_{TMeasy,Rigid}Tire generic/tire/Generic_{Fiala,TMeasy,TMsimple,Pac89,Pac02,Rigid,RigidMesh}Tire \
    hmmwv/tire/HMMWV_{Fiala,TMeasy,TMsimple,Pac89,Pac02,Rigid}Tire jeep/Cherokee_{TMeasy,Rigid}Tire \
    sedan/Sedan_{TMeasy,TMsimple,Pac02,Rigid}Tire duro/Duro_{TMeasy,TMsimple,Rigid}Tire kraz/Kraz_{tractor,trailer}_Tire \
    mtv/FMTV_{TMeasy,Rigid}Tire unimog/U401_{Fiala,TMeasy,TMsimple,Rigid}Tire \
    man/tire/MAN_{TMeasy,TMsimple,Rigid}Tire \
    mrole/mrole_{TMeasy,Rigid}Tire uaz/UAZBUS_{TMeasy,Pac02,Rigid}Tire; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "$root/data/vehicle"
