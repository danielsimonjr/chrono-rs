#!/usr/bin/env bash
# Usage: bash models-two-axle.sh BUILD OUT
# Reads the vehicle classes FEDA_Vehicle and Generic_Vehicle of chrono_models and writes into OUT:
#  - two-axle.tsv: both classes with default parts as the keys of the WheeledVehicle template, whose Input File keys name
#    the part classes of the other tables. This is rust/src/vehicle_models/two-axle.tsv.
#  - models-two-axle.csv, headerless, 17 significant digits: variant, kind and values. Lengths in m, masses in kg,
#    speeds in m/s and rad/s, forces in N.
#    O  the constructor arguments. FEDA_Vehicle: 0, brake (0 shafts, 1 simple), ride height, damper mode, the argument
#       of SetRideHeight before Initialize (-9 for no call). Generic_Vehicle: 1, front and rear suspension, steering,
#       driveline and brake as the C++ enumerators, tierod bodies, anti-roll bar.
#    K  the class of each part: chassis, steering, driveline, then per axle the suspension, wheel and brake of the left
#       and the right side, and the anti-roll bar or none.
#    Q  GetNumberAxles, GetWheelbase, GetMinTurningRadius, GetMaxSteeringAngle, position of the steering and of its link
#       in the chassis frame, then the driven axles.
#    After Initialize at FRAME with the forward speed 3 m/s (and, for FEDA_Vehicle, SetInitWheelAngVel 5, 6, 7, 8 rad/s):
#    C  velocity of the chassis body.
#    B  each body in system order: mass, position, inertia tensor in world axes (xx, yy, zz, xy, xz, yz), angular
#       velocity, velocity.
#    D  each shaft in system order: inertia, speed.
#    W  axle, side, spindle position, GetSpindleOmega, maximum torque of the brake.
#    After a roll of the chassis body by 0.02 rad about the world X axis with 0.3 rad/s, and one update:
#    S  axle, side, the spring length, deformation and force and the shock length, velocity and force of the getters of
#       FEDA_Vehicle.
#    F  what DebugLog prints for springs and shocks of Generic_Vehicle: axle, side, name, length, force.
#    V  what DebugLog prints for constraints: section (the sides of the axles, then the steering), label, components.
#    H  LogHardpointLocations of FEDA_Vehicle: axle, point name, position.
#    Of Generic_Vehicle, for every value of the enumeration in new vehicles:
#    R  axle, mass, radius and inertia of the tierod bodies that Generic_DoubleWishboneFront and Rear can have.
#    T  tire type, class of the tires that CreateAndInitializeTires fits, then mass and moments of inertia of the front
#       left spindle.
#    P  engine type, transmission type, the classes that CreateAndInitializePowertrain builds and the inertia of each
#       shaft that it adds. Mixed pairs also print the two Synchronize samples used by the tests to stderr.
#    L  mixed engine and transmission types, step, applied motor load (N m), motor speed (rad/s), output torque (N m)
# Two choices of FEDA_Vehicle are left out: the damper mode 1 has a shock with internal states, and a chassis collision
# type adds contact shapes.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-two-axle.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_models/vehicle/generic/Generic_Chassis.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_EngineShafts.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_EngineSimple.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_EngineSimpleMap.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_ManualTransmissionShafts.h"
#include <cxxabi.h>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <sstream>
#include <typeinfo>
#include "models-suspension.h"

#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeShafts.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_models/vehicle/feda/FEDA_Vehicle.h"
#include "chrono_models/vehicle/generic/Generic_Vehicle.h"
#include "chrono_models/vehicle/generic/suspension/Generic_DoubleWishbone.h"

using namespace modelsusp;
using feda::FEDA_Vehicle;
using generic::Generic_Vehicle;
using ST = SuspensionTypeWV;

// The class name of a part without its namespace.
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

// Everything that `call` prints, with 17 significant digits.
static std::string printed(const std::function<void()>& call) {
    std::ostringstream text;
    text << std::setprecision(17);
    auto* old = std::cout.rdbuf(text.rdbuf());
    const auto precision = std::cout.precision(17);
    call();
    std::cout.precision(precision);
    std::cout.rdbuf(old);
    return text.str();
}

// A printed line as its label and its trailing numbers.
struct Line {
    std::string label;
    std::vector<double> v;
};
static Line line(const std::string& text) {
    std::istringstream in(text);
    std::vector<std::string> words;
    for (std::string w; in >> w;)
        words.push_back(w);
    Line l;
    auto number = [](const std::string& w, double& x) {
        char* end;
        x = std::strtod(w.c_str(), &end);
        return !w.empty() && *end == 0;
    };
    double x;
    size_t first = words.size();
    while (first > 0 && number(words[first - 1], x))
        first--;
    for (size_t i = 0; i < first; i++)
        l.label += (i ? " " : "") + words[i];
    for (size_t i = first; i < words.size(); i++) {
        number(words[i], x);
        l.v.push_back(x);
    }
    return l;
}

static std::ofstream csv;
static int variant = 0;
static std::ostream& row(const char* kind) { return csv << variant << ',' << kind; }
static void xyz(const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

static const ChCoordsys<> FRAME(ChVector3d(1.5, -0.7, 0.9),
                                QuatFromAngleZ(0.4) * QuatFromAngleY(-0.05) * QuatFromAngleX(0.03));

static Doc doc(const std::string& vehicle, const std::string& name, ChWheeledVehicle& v) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Vehicle", "WheeledVehicle");
    d.s("Chassis|Input File", cls(v.GetChassis()));
    for (int i = 0; i < 2; i++) {
        auto& a = *v.GetAxle(i);
        const std::string k = "Axles[" + std::to_string(i) + "]|";
        d.s(k + "Suspension Input File", cls(a.m_suspension));
        d.v3(k + "Suspension Location", a.m_suspension->GetRelPosition());
        if (i == 0)
            d.n(k + "Steering Index", 0);
        d.s(k + "Left Wheel Input File", cls(a.m_wheels[0]));
        d.s(k + "Right Wheel Input File", cls(a.m_wheels[1]));
        d.s(k + "Left Brake Input File", cls(a.m_brake_left));
        d.s(k + "Right Brake Input File", cls(a.m_brake_right));
        if (a.m_antirollbar) {
            d.s(k + "Antirollbar Input File", cls(a.m_antirollbar));
            d.v3(k + "Antirollbar Location", a.m_antirollbar->m_rel_loc);
        }
    }
    const auto& x = v.GetSteering(0)->GetRelTransform();
    d.s("Steering Subsystems[0]|Input File", cls(v.GetSteering(0)));
    d.v3("Steering Subsystems[0]|Location", x.GetPos());
    const auto q = x.GetRot();
    d.v("Steering Subsystems[0]|Orientation", {q.e0(), q.e1(), q.e2(), q.e3()});
    d.n("Wheelbase", v.GetWheelbase());
    d.n("Minimum Turning Radius", v.GetMinTurningRadius());
    d.n("Maximum Steering Angle (deg)", v.GetMaxSteeringAngle() * CH_RAD_TO_DEG);
    d.s("Driveline|Input File", cls(v.GetDriveline()));
    const auto& driven = v.GetDriveline()->GetDrivenAxleIndexes();
    d.v("Driveline|Suspension Indexes", std::vector<double>(driven.begin(), driven.end()));
    return d;
}

static void parts(ChWheeledVehicle& v) {
    row("K") << ',' << cls(v.GetChassis()) << ',' << cls(v.GetSteering(0)) << ',' << cls(v.GetDriveline());
    for (int i = 0; i < 2; i++) {
        auto& a = *v.GetAxle(i);
        csv << ',' << cls(a.m_suspension) << ',' << cls(a.m_wheels[0]) << ',' << cls(a.m_wheels[1]) << ','
            << cls(a.m_brake_left) << ',' << cls(a.m_brake_right) << ',' << (a.m_antirollbar ? cls(a.m_antirollbar) : "none");
    }
    csv << '\n';
    const ChFrame<> ref = v.GetChassis()->GetBody()->GetFrameRefToAbs();
    row("Q") << ',' << v.GetNumberAxles() << ',' << v.GetWheelbase() << ',' << v.GetMinTurningRadius() << ','
             << v.GetMaxSteeringAngle();
    xyz(v.GetSteering(0)->GetRelTransform().GetPos());
    xyz(ref.TransformPointParentToLocal(v.GetSteering(0)->GetSteeringLink()->GetPos()));
    for (int i : v.GetDriveline()->GetDrivenAxleIndexes())
        csv << ',' << i;
    csv << '\n';
}

static double torque(ChBrake& brake) {
    if (auto* b = dynamic_cast<ChBrakeSimple*>(&brake))
        return b->GetMaxBrakingTorque();
    return dynamic_cast<ChBrakeShafts&>(brake).GetMaxBrakingTorque();
}

static void installed_vehicle(ChWheeledVehicle& v) {
    row("C");
    xyz(v.GetChassisBody()->GetPosDt());
    csv << '\n';
    for (const auto& b : v.GetSystem()->GetBodies()) {
        const ChMatrix33<> R(b->GetFrameCOMToAbs().GetRot());
        const ChMatrix33<> J = R * b->GetInertia() * R.transpose();
        row("B") << ',' << b->GetMass();
        xyz(b->GetPos());
        csv << ',' << J(0, 0) << ',' << J(1, 1) << ',' << J(2, 2) << ',' << J(0, 1) << ',' << J(0, 2) << ',' << J(1, 2);
        xyz(b->GetAngVelParent());
        xyz(b->GetPosDt());
        csv << '\n';
    }
    for (const auto& shaft : v.GetSystem()->GetShafts()) row("D") << ',' << shaft->GetInertia() << ',' << shaft->GetPosDt() << '\n';
    for (int a = 0; a < 2; a++)
        for (auto side : {LEFT, RIGHT}) {
            row("W") << ',' << a << ',' << side;
            xyz(v.GetSpindlePos(a, side));
            auto& axle = *v.GetAxle(a);
            csv << ',' << v.GetSpindleOmega(a, side) << ',' << torque(*(side == LEFT ? axle.m_brake_left : axle.m_brake_right))
                << '\n';
        }
    // The rate after the rotation: SetRot keeps the rate in body axes.
    auto chassis = v.GetChassisBody();
    chassis->SetRot(QuatFromAngleX(0.02) * chassis->GetRot());
    chassis->SetPosDt(VNULL);
    chassis->SetAngVelParent(ChVector3d(0.3, 0, 0));
    v.GetSystem()->Update();
}

// ChDoubleWishbone prints the last component of the tierod universal joint on a line of its own, and the log of the bell
// crank of ChSolidAxle reads past the end of its one-row vector (ChSolidAxle.cpp:593-599): that row only is kept.
static void violations(const std::string& text) {
    std::istringstream in(text);
    std::vector<std::pair<int, Line>> lines;
    int section = -1;
    for (std::string s; std::getline(in, s);) {
        if (s.rfind("----", 0) == 0) {
            section++;
            continue;
        }
        const Line l = line(s);
        if (l.v.empty() && l.label.empty())
            continue;
        if (l.label.empty())
            lines.back().second.v.insert(lines.back().second.v.end(), l.v.begin(), l.v.end());
        else
            lines.push_back({section, l});
    }
    for (auto& [at, l] : lines) {
        if (l.label == "Bell Crank point-plane")
            l.v.resize(1);
        row("V") << ',' << at << ',' << l.label;
        for (double x : l.v)
            csv << ',' << x;
        csv << '\n';
    }
}

static void feda_vehicle(BrakeType brake, int ride, int damper, int set) {
    FEDA_Vehicle v(false, brake, ChContactMethod::NSC, CollisionType::NONE, ride, damper);
    row("O") << ",0," << (int)brake << ',' << ride << ',' << damper << ',' << set << '\n';
    if (set != -9)
        v.SetRideHeight(set);
    v.SetInitWheelAngVel({5, 6, 7, 8});
    v.Initialize(FRAME, 3);
    parts(v);
    installed_vehicle(v);
    for (int a = 0; a < 2; a++)
        for (auto side : {LEFT, RIGHT}) {
            row("S") << ',' << a << ',' << side;
            for (double x : {v.GetSpringLength(a, side), v.GetSpringDeformation(a, side), v.GetSpringForce(a, side),
                             v.GetShockLength(a, side), v.GetShockVelocity(a, side), v.GetShockForce(a, side)})
                csv << ',' << x;
            csv << '\n';
        }
    violations(printed([&] { v.DebugLog(OUT_CONSTRAINTS); }));
    std::istringstream in(printed([&] { v.LogHardpointLocations(); }));
    int axle = -1;
    for (std::string s; std::getline(in, s);) {
        if (s.rfind("----", 0) == 0) {
            axle++;
            continue;
        }
        Line l = line(s);
        if (l.v.size() != 3)
            continue;
        row("H") << ',' << axle << ',' << l.label;
        xyz(ChVector3d(l.v[0], l.v[1], l.v[2]));
        csv << '\n';
    }
    // DebugLog of springs and shocks prints the values of the getters.
    for (int what : {OUT_SPRINGS, OUT_SHOCKS}) {
        std::istringstream log(printed([&] { v.DebugLog(what); }));
        std::vector<std::vector<double>> values;
        for (std::string s; std::getline(log, s);)
            if (Line l = line(s); l.v.size() == 4)
                values.push_back(l.v);
        if (values.size() != 3)
            throw std::runtime_error("unexpected log");
        for (int k = 0; k < 4; k++) {
            const VehicleSide side = k % 2 ? RIGHT : LEFT;
            const int a = k / 2;
            const double force = what == OUT_SPRINGS ? v.GetSpringForce(a, side) : v.GetShockForce(a, side);
            const double length = what == OUT_SPRINGS ? v.GetSpringLength(a, side) : v.GetShockLength(a, side);
            if (values[0][k] != length || values[2][k] != force)
                throw std::runtime_error("the log differs from the getters");
        }
    }
    variant++;
}

struct Choice {
    ST front, rear;
    SteeringTypeWV steering;
    DrivelineTypeWV drive;
    BrakeType brake;
    bool tierods, bar;
};
static const Choice DEFAULT{ST::DOUBLE_WISHBONE, ST::DOUBLE_WISHBONE, SteeringTypeWV::RACK_PINION, DrivelineTypeWV::AWD,
                            BrakeType::SIMPLE, false, false};
static std::unique_ptr<Generic_Vehicle> make(const Choice& c) {
    auto v = std::make_unique<Generic_Vehicle>(false, c.front, c.rear, c.steering, c.drive, c.brake, c.tierods, c.bar);
    v->Initialize(FRAME, 3);
    return v;
}

// Prescribe the driveline speed and fix the chassis so the powertrain can
// be measured without feedback from the suspension and tires.
template <class Engine, class Gearbox>
static void rolling(int e, int t) {
    ChSystemSMC sys;
    auto chassis = chrono_types::make_shared<generic::Generic_Chassis>("frame");
    chassis->m_body = chrono_types::make_shared<ChBodyAuxRef>();
    sys.AddBody(chassis->m_body);
    chassis->m_body->SetFixed(true);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(500);
    sys.GetSolver()->AsIterative()->SetTolerance(1e-13);
    auto engine = chrono_types::make_shared<Engine>("engine");
    auto transmission = chrono_types::make_shared<Gearbox>("transmission");
    ChPowertrainAssembly assembly(engine, transmission);
    assembly.Initialize(chassis);
    DriverInputs inputs{};
    inputs.m_throttle = 0.5;
    const auto& motor = sys.GetShafts().front();
    for (int i = 0; i < 6; ++i) {
        assembly.Synchronize(i * 0.001, inputs, 12.);
        assembly.Advance(0.001);
        sys.DoStepDynamics(0.001);
        row("L") << ',' << e << ',' << t << ',' << i + 1 << ',' << motor->GetAppliedLoad() << ',' << motor->GetPosDt()
                 << ',' << transmission->GetOutputDriveshaftTorque() << '\n';
    }
}

static void generic_vehicle(const Choice& c) {
    auto p = make(c);
    auto& v = *p;
    row("O") << ",1," << (int)c.front << ',' << (int)c.rear << ',' << (int)c.steering << ',' << (int)c.drive << ','
             << (int)c.brake << ',' << c.tierods << ',' << c.bar << '\n';
    parts(v);
    installed_vehicle(v);
    std::istringstream in(printed([&] { v.DebugLog(OUT_SPRINGS); }));
    for (std::string s; std::getline(in, s);) {
        // "Front Left  NAME  Length: L m, Force: F N"
        const size_t at = s.find(" Length: ");
        if (at == std::string::npos)
            continue;
        double length, force;
        if (std::sscanf(s.c_str() + at, " Length: %lf m, Force: %lf N", &length, &force) != 2)
            throw std::runtime_error("unexpected log");
        std::string name = s.substr(12, at - 12);
        name.erase(name.find_last_not_of(' ') + 1);
        row("F") << ',' << (s.rfind("Rear", 0) == 0) << ',' << (s.compare(6, 5, "Right") == 0) << ',' << name << ',' << length
                 << ',' << force << '\n';
    }
    violations(printed([&] { v.DebugLog(OUT_CONSTRAINTS); }));
    variant++;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    SetChronoDataPath(argv[2]);
    vehicle::SetVehicleDataPath(std::string(argv[2]) + "vehicle/");
    std::ofstream table(dir + "/two-axle.tsv");
    csv.open(dir + "/models-two-axle.csv");
    csv << std::setprecision(17);
    {
        FEDA_Vehicle v(false, BrakeType::SIMPLE, ChContactMethod::NSC, CollisionType::NONE, 1, 2);
        v.Initialize(FRAME, 0);
        doc("feda", "FEDA_Vehicle", v).tsv(table);
        doc("generic", "Generic_Vehicle", *make(DEFAULT)).tsv(table);
    }
    feda_vehicle(BrakeType::SIMPLE, 1, 2, -9);
    feda_vehicle(BrakeType::SHAFTS, 0, 3, 2);
    feda_vehicle(BrakeType::SIMPLE, 5, 3, -4);
    const auto rack = SteeringTypeWV::RACK_PINION, pitman = SteeringTypeWV::PITMAN_ARM;
    const auto awd = DrivelineTypeWV::AWD, fwd = DrivelineTypeWV::FWD, rwd = DrivelineTypeWV::RWD,
               simple = DrivelineTypeWV::SIMPLE;
    const auto hub = BrakeType::SIMPLE, shafts = BrakeType::SHAFTS;
    generic_vehicle(DEFAULT);
    generic_vehicle({ST::DOUBLE_WISHBONE, ST::RIGID_SUSPENSION, pitman, rwd, shafts, true, true});
    generic_vehicle({ST::DOUBLE_WISHBONE, ST::DOUBLE_WISHBONE, rack, fwd, hub, true, false});
    generic_vehicle({ST::DOUBLE_WISHBONE_REDUCED, ST::DOUBLE_WISHBONE_REDUCED, rack, awd, hub, false, true});
    generic_vehicle({ST::SOLID_AXLE, ST::SOLID_AXLE, pitman, awd, shafts, false, true});
    generic_vehicle({ST::MULTI_LINK, ST::MULTI_LINK, rack, simple, hub, false, true});
    generic_vehicle({ST::HENDRICKSON_PRIMAXX, ST::HENDRICKSON_PRIMAXX, rack, rwd, hub, false, true});
    generic_vehicle({ST::MACPHERSON_STRUT, ST::MACPHERSON_STRUT, rack, simple, shafts, false, true});
    generic_vehicle({ST::MACPHERSON_STRUT, ST::RIGID_PINNED, pitman, fwd, shafts, false, false});
    generic::Generic_DoubleWishboneFront front("s", true);
    generic::Generic_DoubleWishboneRear rear("s", true);
    for (DW* x : {(DW*)&front, (DW*)&rear}) {
        row("R") << ',' << (x == &rear) << ',' << x->getTierodMass() << ',' << x->getTierodRadius();
        xyz(x->getTierodInertia());
        csv << '\n';
    }
    for (int t = 0; t <= (int)TireModelType::TMSIMPLE; t++) {
        auto v = make(DEFAULT);
        printed([&] { v->CreateAndInitializeTires((TireModelType)t, VisualizationType::NONE); });
        const std::string name = cls(v->GetWheel(0, LEFT)->GetTire());
        for (int a = 0; a < 2; a++)
            for (auto side : {LEFT, RIGHT})
                if (cls(v->GetWheel(a, side)->GetTire()) != name)
                    throw std::runtime_error("different tires");
        auto spindle = v->GetAxle(0)->m_suspension->GetSpindle(LEFT);
        row("T") << ',' << t << ',' << name << ',' << spindle->GetMass();
        xyz(spindle->GetInertiaXX());
        csv << '\n';
    }
    for (int e = 0; e < 3; e++)
        for (int t = 0; t < 4; t++) {
            auto v = make(DEFAULT);
            const size_t first = v->GetSystem()->GetShafts().size();
            v->CreateAndInitializePowertrain((EngineModelType)e, (TransmissionModelType)t);
            row("P") << ',' << e << ',' << t << ',' << cls(v->GetEngine()) << ',' << cls(v->GetTransmission());
            const auto& shafts = v->GetSystem()->GetShafts();
            for (size_t i = first; i < shafts.size(); i++)
                csv << ',' << shafts[i]->GetInertia();
            csv << '\n';

            // At 50% throttle and 12 rad/s, check the one-call delay in both
            // directions without an intervening physics update.
            if ((e == 0) == (t == 1)) {
                DriverInputs driver{};
                driver.m_throttle = 0.5;
                for (int n = 1; n <= 2; ++n) {
                    v->GetPowertrainAssembly()->Synchronize(0., driver, 12.);
                    const auto& motor = shafts.at(first);
                    std::clog << std::setprecision(17) << "mixed " << e << ' ' << t << ' ' << n << " load "
                              << motor->GetAppliedLoad() << " speed " << motor->GetPosDt() << " output "
                              << v->GetTransmission()->GetOutputDriveshaftTorque() << '\n';
                }
            }
        }
    rolling<generic::Generic_EngineShafts, generic::Generic_AutomaticTransmissionSimpleMap>(0, 1);
    for (int t : {0, 2}) {  // The CVT selector falls back to the automatic shaft transmission.
        rolling<generic::Generic_EngineSimpleMap, generic::Generic_AutomaticTransmissionShafts>(1, t);
        rolling<generic::Generic_EngineSimple, generic::Generic_AutomaticTransmissionShafts>(2, t);
    }
    rolling<generic::Generic_EngineSimpleMap, generic::Generic_ManualTransmissionShafts>(1, 3);
    rolling<generic::Generic_EngineSimple, generic::Generic_ManualTransmissionShafts>(2, 3);
    if (!table || !csv)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -DCH_API_COMPILE_MODELS -I"$here"
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
mkdir "$tmp/objects"
find "$models/generic" "$models/feda" -name '*.cpp' ! -name FEDA.cpp -print0 |
    xargs -0 -P 4 -I{} sh -c 'f=$1; o=$2; shift 2; "$@" -c "$f" -o "$o/$(basename "$f" .cpp).o"' _ {} "$tmp/objects" \
        "${CXX:-$compiler}" "${flags[@]}"
"${CXX:-$compiler}" "${flags[@]}" "$tmp/reference.cpp" "$tmp"/objects/*.o \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "$root/data/" > "$tmp/log.txt"
