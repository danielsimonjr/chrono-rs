#!/usr/bin/env bash
# Usage: bash models-truck-logs.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Reads the vehicle classes UAZBUS_Vehicle, UAZBUS_SAEVehicle, LMTV_Vehicle, MTV_Vehicle, mrole_VehicleFull, Duro_Vehicle,
# U401_Vehicle and Kraz_tractor of chrono_models/vehicle and writes into OUT (numbers with 17 significant digits):
#  - trucks-vehicles.tsv: rust/src/vehicle_models/trucks-vehicles.tsv, the descriptions (models-doc.h) of the vehicle
#    classes that vehicles.tsv does not hold, one per set of constructor arguments: UAZBUS_SAEVehicle, LMTV_Vehicle and
#    LMTV_Vehicle_Shafts, MTV_Vehicle_Shafts (walking beam), mrole_VehicleFull and mrole_VehicleFull_Shafts (AWD). The part names are the
#    class names of the compiled subsystems, the locations and limits come from the getters. Documented and compiled
#    values: UAZBUS_SAEVehicle drives the suspension indexes [1, 1] (UAZBUS_SAEVehicle.cpp:105-107) and LMTV_Vehicle too
#    (LMTV_Vehicle.cpp:142-145), both differentials of a 4WD driveline on the rear axle; the description holds [0, 1].
#    A wheelbase of a two-axle class that differs from the axle distance by more than 1 % is a compiled value (as
#    models-vehicles.sh).
#  - placement.csv: each description of the table, and UAZBUS_Vehicle, Duro_Vehicle and U401_Vehicle of vehicles.tsv,
#    after SetInitWheelAngVel({1, 2, 3, 4}) ({1, 2, 3, 4, 3, 4} for MTV_Vehicle) and Initialize at (1, 2, 0.5)
#    turned 0.3 rad about Z with a forward speed of 3 m/s: name, body count, mass of the bodies [kg], ChVehicle::GetMass
#    [kg], center of mass of the main chassis xyz [m], GetWheelbase [m], GetMinTurningRadius [m], GetMaxSteeringAngle
#    [rad], center of mass of the rear chassis xyz [m] (0 for none), number of axles, then per axle and side the
#    spindle position xyz [m] and GetSpindleOmega [rad/s].
#  - queries.csv: the vehicles of the audit rows after Initialize at (0, 0, 0.5), a roll of every chassis body (see
#    `disturb`) and one ChSystem::Update: name, axle, side, GetSpringLength [m], GetSpringDeformation [m],
#    GetSpringForce [N], GetShockLength [m], GetShockVelocity [m/s], GetShockForce [N]. The getters of UAZBUS_Vehicle,
#    UAZBUS_SAEVehicle, LMTV_Vehicle and MTV_Vehicle cast every axle to the class of the front axle, which is undefined
#    for the others: their rear axles are read through their own classes.
#  - hardpoints.csv: LogHardpointLocations of the vehicles, parsed from the output stream: name, axle block in the
#    order of the log, label as compiled, xyz. Rear blocks of the four vehicles above are printed through their own class.
#  - violations.csv: the constraint block of DebugLog(OUT_CONSTRAINTS) in the state of queries.csv once every free
#    body is displaced (see `displace`), parsed from the output stream: name, axle, side (2 for a steering subsystem, whose index is in the axle column), label, components.
#  - springs.txt: the spring and shock blocks of DebugLog(OUT_SPRINGS | OUT_SHOCKS) in the same state, of the vehicles
#    whose getters are defined on every axle (mrole_VehicleFull, Kraz_tractor), as printed.
#  - links.csv: the cylinders of Duro_Vehicle::AddVisualizationLink on the six stabilizer bodies, the vehicle at
#    (1, 2, 0.5) turned 0.3 rad about Z: body (index among the six in system order), both end points xyz in the body frame
#    [m], radius [m], color rgb.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-truck-logs.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cxxabi.h>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <typeinfo>
#include "models-doc.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChDeDionAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChDoubleWishbone.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChPushPipeAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSAELeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSAEToeBarLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSolidThreeLinkAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChToeBarDeDionAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChToeBarLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChToeBarPushPipeAxle.h"
#include "chrono_models/vehicle/duro/Duro_Vehicle.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor.h"
#include "chrono_models/vehicle/mrole/mrole_VehicleFull.h"
#include "chrono_models/vehicle/mtv/LMTV_Vehicle.h"
#include "chrono_models/vehicle/mtv/MTV_Vehicle.h"
#include "chrono_models/vehicle/uaz/UAZBUS_SAEVehicle.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Vehicle.h"
#include "chrono_models/vehicle/unimog/U401_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

// Class name of a part, without its namespace.
template <class P>
static std::string cls(const std::shared_ptr<P>& p) {
    if (!p)
        throw std::runtime_error("missing part");
    int status = 0;
    const auto& part = *p;
    std::unique_ptr<char, void (*)(void*)> name(abi::__cxa_demangle(typeid(part).name(), nullptr, nullptr, &status),
                                               std::free);
    if (status != 0)
        throw std::runtime_error("demangle failed");
    std::string s = name.get();
    return s.substr(s.rfind(':') + 1);
}

static void push(std::ostream& o, const ChVector3d& x) { o << ',' << x.x() << ',' << x.y() << ',' << x.z(); }

static std::ofstream table, placement, queries, hardpoints, violations, springs_log;

// Row of placement.csv of an initialized vehicle.
static void place_row(const std::string& name, ChWheeledVehicle& v) {
    const auto& axles = v.GetAxles();
    double mass = 0;
    for (auto& b : v.GetSystem()->GetBodies())
        mass += b->GetMass();
    placement << name << ',' << v.GetSystem()->GetBodies().size() << ',' << mass << ',' << v.GetMass();
    push(placement, v.GetChassisBody()->GetFrameCOMToAbs().GetPos());
    placement << ',' << v.GetWheelbase() << ',' << v.GetMinTurningRadius() << ',' << v.GetMaxSteeringAngle();
    push(placement, !v.m_chassis_rear.empty() ? v.m_chassis_rear[0]->GetBody()->GetFrameCOMToAbs().GetPos() : ChVector3d(0));
    placement << ',' << axles.size();
    for (size_t i = 0; i < axles.size(); i++)
        for (auto side : {LEFT, RIGHT}) {
            push(placement, axles[i]->m_suspension->GetSpindlePos(side));
            placement << ',' << v.GetSpindleOmega((int)i, side);
        }
    placement << '\n';
}

// Describe and place `v`; `steer` gives the steering subsystem of each axle (-1 for none).
static void describe(const std::string& vehicle, const std::string& name, ChWheeledVehicle& v, std::vector<int> steer,
                     std::vector<double> driven) {
    v.Initialize(ChCoordsys<>(ChVector3d(1, 2, 0.5), QuatFromAngleZ(0.3)), 3);
    Doc d;
    modeldoc::header(d, vehicle, name, "Vehicle", "WheeledVehicle");
    d.s("Chassis|Input File", cls(v.GetChassis()));
    const bool rear = !v.m_chassis_rear.empty();
    const bool beam = !v.m_subchassis.empty();
    if (rear) {
        d.s("Rear Chassis[0]|Input File", cls(v.m_chassis_rear[0]));
        d.s("Rear Chassis[0]|Connector Input File", cls(v.m_chassis_connectors[0]));
        d.n("Rear Chassis[0]|Chassis Index", -1);
    }
    if (beam) {
        d.s("Subchassis[0]|Input File", cls(v.m_subchassis[0]));
        d.v3("Subchassis[0]|Subchassis Location", v.m_subchassis[0]->GetLocation());
        d.n("Subchassis[0]|Chassis Index", 0);
    }
    const auto& axles = v.GetAxles();
    for (size_t i = 0; i < axles.size(); i++) {
        const auto& a = axles[i];
        const std::string k = "Axles[" + std::to_string(i) + "]|";
        d.s(k + "Suspension Input File", cls(a->m_suspension));
        d.v3(k + "Suspension Location", a->m_suspension->GetRelPosition());
        if (steer[i] >= 0)
            d.n(k + "Steering Index", steer[i]);
        if (rear && i > 0)
            d.n(k + "Chassis Index", 0);
        if (beam && i > 0)
            d.n(k + "Subchassis Index", 0);
        d.s(k + "Left Wheel Input File", cls(a->m_wheels[0]));
        d.s(k + "Right Wheel Input File", cls(a->m_wheels[1]));
        d.s(k + "Left Brake Input File", cls(a->m_brake_left));
        d.s(k + "Right Brake Input File", cls(a->m_brake_right));
    }
    for (size_t i = 0; i < v.GetSteerings().size(); i++) {
        const auto& s = v.GetSteerings()[i];
        const std::string k = "Steering Subsystems[" + std::to_string(i) + "]|";
        d.s(k + "Input File", cls(s));
        d.v3(k + "Location", s->GetRelTransform().GetPos());
        const ChQuaternion<> q = s->GetRelTransform().GetRot();
        d.v(k + "Orientation", {q.e0(), q.e1(), q.e2(), q.e3()});
    }
    // The distance of the first and the last axle along the vehicle at Initialize.
    const auto& frame = v.GetChassisBody()->GetFrameRefToAbs();
    auto local = [&](size_t i) {
        const auto& s = axles[i]->m_suspension;
        return frame.TransformPointParentToLocal(0.5 * (s->GetSpindlePos(LEFT) + s->GetSpindlePos(RIGHT))).x();
    };
    const double distance = local(0) - local(axles.size() - 1);
    const double declared = v.GetWheelbase();
    if (axles.size() > 2 || std::abs(distance - declared) <= 0.01 * distance) {
        d.n("Wheelbase", declared);
    } else {
        // The front connector point of the rear chassis lies on the rear connector point of the main chassis.
        d.n("Wheelbase", axles.front()->m_suspension->GetRelPosition().x() - axles.back()->m_suspension->GetRelPosition().x());
        d.compiled("Wheelbase", 'n', {declared});
    }
    d.n("Minimum Turning Radius", v.GetMinTurningRadius());
    d.n("Maximum Steering Angle (deg)", v.GetMaxSteeringAngle() * CH_RAD_TO_DEG);
    d.s("Driveline|Input File", cls(v.GetDriveline()));
    const auto& compiled = v.GetDriveline()->GetDrivenAxleIndexes();
    const std::vector<double> c(compiled.begin(), compiled.end());
    d.v("Driveline|Suspension Indexes", driven);
    if (c != driven)
        d.compiled("Driveline|Suspension Indexes", 'v', c);
    d.tsv(table);
    place_row(name, v);
}

// Rolls a chassis body 0.02 rad about the world X axis through its center of mass and gives it a roll rate of
// 0.3 rad/s about that axis, so that the left and right springs and shocks differ in length, velocity and force.
static void disturb(const std::shared_ptr<ChBody>& b) {
    b->SetRot(QuatFromAngleX(0.02) * b->GetRot());
    b->SetAngVelParent(ChVector3d(0.3, 0, 0));
}

static void place(ChWheeledVehicle& v) {
    v.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    disturb(v.GetChassisBody());
    for (auto& c : v.m_chassis_rear)
        disturb(c->GetBody());
    v.GetSystem()->Update();
}

// Displaces every free body by 1e-3 (sin a, sin(2a + 1), sin(3a + 2)) m and turns it by the rotation vector
// 1e-2 (cos a, cos(2a + 1), cos(3a + 2)) in world axes, a = 37 x + 11 y + 5 z + mass of its center and mass, so that
// every joint opens (as suspension-queries.sh).
static void displace(ChWheeledVehicle& v) {
    for (auto& b : v.GetSystem()->GetBodies()) {
        if (b->IsFixed())
            continue;
        const ChVector3d p = b->GetPos();
        const double a = 37 * p.x() + 11 * p.y() + 5 * p.z() + b->GetMass();
        b->SetPos(p + 1e-3 * ChVector3d(std::sin(a), std::sin(2 * a + 1), std::sin(3 * a + 2)));
        const ChVector3d turn = 1e-2 * ChVector3d(std::cos(a), std::cos(2 * a + 1), std::cos(3 * a + 2));
        b->SetRot(QuatFromRotVec(turn) * b->GetRot());
    }
    v.GetSystem()->Update();
}

// Row of queries.csv from an object with the getters `length(side)` and so on.
template <typename S>
static void query(const std::string& name, int axle, const S& s) {
    for (auto side : {LEFT, RIGHT}) {
        queries << name << ',' << axle << ',' << (int)side;
        for (double x : {s.GetSpringLength(side), s.GetSpringDeformation(side), s.GetSpringForce(side), s.GetShockLength(side),
                         s.GetShockVelocity(side), s.GetShockForce(side)})
            queries << ',' << x;
        queries << '\n';
    }
}

// The getters of a vehicle class on one axle.
template <typename V>
struct Getters {
    V& v;
    int axle;
    double GetSpringLength(VehicleSide s) const { return v.GetSpringLength(axle, s); }
    double GetSpringDeformation(VehicleSide s) const { return v.GetSpringDeformation(axle, s); }
    double GetSpringForce(VehicleSide s) const { return v.GetSpringForce(axle, s); }
    double GetShockLength(VehicleSide s) const { return v.GetShockLength(axle, s); }
    double GetShockVelocity(VehicleSide s) const { return v.GetShockVelocity(axle, s); }
    double GetShockForce(VehicleSide s) const { return v.GetShockForce(axle, s); }
};

template <typename F>
static std::string captured(F f) {
    std::ostringstream text;
    text << std::setprecision(17);
    auto* old = std::cout.rdbuf(text.rdbuf());
    const auto digits = std::cout.precision(17);
    f();
    std::cout.precision(digits);
    std::cout.rdbuf(old);
    return text.str();
}

static std::string trim(const std::string& s) {
    const auto a = s.find_first_not_of(' '), b = s.find_last_not_of(' ');
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}

// Splits "label  number  number ..." into the label and the numbers.
static bool split(const std::string& line, std::string& label, std::vector<std::string>& numbers) {
    std::istringstream in(line);
    std::vector<std::string> words;
    for (std::string w; in >> w;)
        words.push_back(w);
    numbers.clear();
    while (!words.empty()) {
        char* end = nullptr;
        std::strtod(words.back().c_str(), &end);
        if (*end)
            break;
        numbers.insert(numbers.begin(), words.back());
        words.pop_back();
    }
    label.clear();
    for (auto& w : words)
        label += (label.empty() ? "" : " ") + w;
    return !label.empty() && !numbers.empty();
}

static void points(const std::string& name, const std::string& text, int block = -1) {
    std::istringstream in(text);
    std::string label;
    std::vector<std::string> numbers;
    for (std::string line; std::getline(in, line);) {
        if (line.rfind("----", 0) == 0) {
            block++;
        } else if (split(line, label, numbers)) {
            hardpoints << name << ',' << block << ',' << label;
            for (auto& x : numbers)
                hardpoints << ',' << x;
            hardpoints << '\n';
        }
    }
}

static void constraints(const std::string& name, const std::string& text) {
    std::istringstream in(text);
    std::string label;
    std::vector<std::string> numbers;
    int axle = -1, side = 0;
    for (std::string line; std::getline(in, line);) {
        int i;
        if (std::sscanf(line.c_str(), "---- AXLE %d", &i) == 1) {
            axle = i;
            side = line.find("RIGHT") != std::string::npos;
        } else if (std::sscanf(line.c_str(), "---- STEERING subsystem %d", &i) == 1) {
            axle = i;
            side = 2;
        } else if (split(line, label, numbers)) {
            // The draglink of ChToeBarDeDionAxle ends in two spherical joints: the log reads a fourth value past the end
            // of the vector (ChToeBarDeDionAxle.cpp:523-530), memory that differs between runs.
            if (name == "Duro_Vehicle" && label == "Draglink universal")
                numbers.resize(3);
            violations << name << ',' << axle << ',' << side << ',' << label;
            for (auto& x : numbers)
                violations << ',' << x;
            violations << '\n';
        }
    }
}

template <typename S>
static std::shared_ptr<S> suspension(ChWheeledVehicle& v, int axle) {
    auto s = std::dynamic_pointer_cast<S>(v.GetAxle(axle)->m_suspension);
    if (!s)
        throw std::runtime_error("another suspension template");
    return s;
}

// A vehicle whose getters are defined on every axle.
template <typename V>
static void whole(const std::string& name, V& v, bool text) {
    place(v);
    for (int a = 0; a < (int)v.GetNumberAxles(); a++)
        query(name, a, Getters<V>{v, a});
    points(name, captured([&] { v.LogHardpointLocations(); }));
    if (text)
        springs_log << name << '\n' << captured([&] { v.DebugLog(OUT_SPRINGS | OUT_SHOCKS); });
    displace(v);
    constraints(name, captured([&] { v.DebugLog(OUT_CONSTRAINTS); }));
}

// A vehicle whose rear getters cast to the class of the front axle: front class F, rear class R on axles 1 to n - 1.
template <typename F, typename R, typename V>
static void front(const std::string& name, V& v, bool log) {
    place(v);
    query(name, 0, Getters<V>{v, 0});
    for (int a = 1; a < (int)v.GetNumberAxles(); a++)
        query(name, a, *suspension<R>(v, a));
    if (log) {
        points(name, captured([&] { v.LogHardpointLocations(); }));
    } else {
        points(name, captured([&] { suspension<F>(v, 0)->LogHardpointLocations(ChVector3d(0), false); }), 0);
        points(name, captured([&] { suspension<R>(v, 1)->LogHardpointLocations(ChVector3d(0), false); }), 1);
    }
    displace(v);
    constraints(name, captured([&] { v.DebugLog(OUT_CONSTRAINTS); }));
}

// The stabilizer bodies are the last six of the vehicle.
static void links(std::ofstream& f) {
    duro::Duro_Vehicle v(false, BrakeType::SHAFTS, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC);
    v.Initialize(ChCoordsys<>(ChVector3d(1, 2, 0.5), QuatFromAngleZ(0.3)), 0);
    const auto& bodies = v.GetSystem()->GetBodies();
    f << std::setprecision(17);
    for (int i = 0; i < 6; i++) {
        for (auto& s : bodies[bodies.size() - 6 + i]->GetVisualModel()->GetShapeInstances()) {
            auto cyl = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape);
            if (!cyl)
                throw std::runtime_error("another shape");
            const ChVector3d half = s.frame.GetRotMat().GetAxisZ() * (cyl->GetHeight() / 2);
            f << i;
            for (auto& p : {s.frame.GetPos() - half, s.frame.GetPos() + half})
                f << ',' << p.x() << ',' << p.y() << ',' << p.z();
            const auto c = cyl->GetColor();
            f << ',' << cyl->GetRadius() << ',' << c.R << ',' << c.G << ',' << c.B << '\n';
        }
    }
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    SetVehicleDataPath(std::string(argv[2]) + "/data/vehicle/");
    table.open(dir + "/trucks-vehicles.tsv");
    for (auto [f, n] : {std::pair<std::ofstream*, const char*>{&placement, "placement.csv"}, {&queries, "queries.csv"},
                        {&hardpoints, "hardpoints.csv"}, {&violations, "violations.csv"}, {&springs_log, "springs.txt"}}) {
        f->open(dir + "/" + n);
        *f << std::setprecision(17);
    }
    {
        std::ofstream f(dir + "/links.csv");
        links(f);
    }
    const auto nsc = ChContactMethod::NSC;
    const auto arm = SteeringTypeWV::PITMAN_ARM;
    const auto simple = BrakeType::SIMPLE, shafts = BrakeType::SHAFTS;
    const std::vector<double> omega{1, 2, 3, 4}, omega6{1, 2, 3, 4, 3, 4};
    {
        uaz::UAZBUS_SAEVehicle v(false, arm, nsc);
        v.SetInitWheelAngVel(omega);
        describe("uaz", "UAZBUS_SAEVehicle", v, {0, -1}, {0, 1});
    }
    for (auto brake : {simple, shafts}) {
        const std::string end = brake == simple ? "" : "_Shafts";
        {
            fmtv::LMTV_Vehicle v(false, brake, arm, nsc);
            v.SetInitWheelAngVel(omega);
            describe("mtv", "LMTV_Vehicle" + end, v, {0, -1}, {0, 1});
        }
        if (brake == shafts) {
            fmtv::MTV_Vehicle v(false, true, brake, nsc);
            v.SetInitWheelAngVel(omega6);
            describe("mtv", "MTV_Vehicle" + end, v, {0, -1, -1}, {1, 2});
        }
        {
            mrole::mrole_VehicleFull v(false, DrivelineTypeWV::AWD, brake, arm, false, nsc, CollisionType::NONE);
            v.SetInitWheelAngVel(omega);
            describe("mrole", "mrole_VehicleFull" + end, v, {0, 1, -1, -1}, {2, 3});
        }
    }
    {
        uaz::UAZBUS_Vehicle v(false, simple, arm, nsc);
        v.SetInitWheelAngVel(omega);
        v.Initialize(ChCoordsys<>(ChVector3d(1, 2, 0.5), QuatFromAngleZ(0.3)), 3);
        place_row("UAZBUS_Vehicle", v);
    }
    {
        duro::Duro_Vehicle v(false, shafts, arm, nsc);
        v.SetInitWheelAngVel(omega);
        v.Initialize(ChCoordsys<>(ChVector3d(1, 2, 0.5), QuatFromAngleZ(0.3)), 3);
        place_row("Duro_Vehicle", v);
    }
    {
        unimog::U401_Vehicle v(false, shafts, arm, nsc);
        v.SetInitWheelAngVel(omega);
        v.Initialize(ChCoordsys<>(ChVector3d(1, 2, 0.5), QuatFromAngleZ(0.3)), 3);
        place_row("U401_Vehicle", v);
    }
    {
        uaz::UAZBUS_Vehicle v(false, simple, arm, nsc);
        front<ChToeBarLeafspringAxle, ChLeafspringAxle>("UAZBUS_Vehicle", v, false);
    }
    {
        uaz::UAZBUS_SAEVehicle v(false, arm, nsc);
        front<ChSAEToeBarLeafspringAxle, ChSAELeafspringAxle>("UAZBUS_SAEVehicle", v, false);
    }
    {
        fmtv::LMTV_Vehicle v(false, simple, arm, nsc);
        front<ChToeBarLeafspringAxle, ChLeafspringAxle>("LMTV_Vehicle", v, false);
    }
    {
        fmtv::MTV_Vehicle v(false, true, simple, nsc);
        front<ChToeBarLeafspringAxle, ChSolidThreeLinkAxle>("MTV_Vehicle", v, false);
    }
    {
        duro::Duro_Vehicle v(false, shafts, arm, nsc);
        front<ChToeBarDeDionAxle, ChDeDionAxle>("Duro_Vehicle", v, true);
    }
    {
        unimog::U401_Vehicle v(false, shafts, arm, nsc);
        front<ChToeBarPushPipeAxle, ChPushPipeAxle>("U401_Vehicle", v, true);
    }
    {
        mrole::mrole_VehicleFull v(false, DrivelineTypeWV::AWD, simple, arm, false, nsc, CollisionType::NONE);
        whole("mrole_VehicleFull", v, true);
    }
    {
        kraz::Kraz_tractor v(false, CollisionType::NONE, nsc);
        whole("Kraz_tractor", v, true);
    }
}
CPP
models="$root/src/chrono_models/vehicle"
# One compiler process per source, as many at a time as there are processors.
export CXX_COMMAND="${CXX:-$compiler}" OBJECTS="$tmp/objects"
mkdir "$OBJECTS"
printf '%s\0' "$tmp/main.cpp" "$models"/uaz/*.cpp "$models"/duro/*.cpp "$models"/unimog/*.cpp "$models"/kraz/Kraz_t*.cpp \
    "$models"/mtv/*.cpp "$models"/mtv/powertrain/*.cpp "$models"/mrole/*.cpp "$models"/mrole/driveline/*.cpp \
    "$models"/mrole/powertrain/*.cpp |
    xargs -0 -P "$(nproc)" -I{} sh -c 'file=$1; shift; "$CXX_COMMAND" "$@" -c "$file" -o "$OBJECTS/$(basename "$file").o"' sh {} \
        -std=c++17 -O1 -DNDEBUG -fno-access-control -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" \
        -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
"$CXX_COMMAND" "$OBJECTS"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$out" "$root"
