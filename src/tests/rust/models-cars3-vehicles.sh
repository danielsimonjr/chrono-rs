#!/usr/bin/env bash
# Usage: bash models-cars3-vehicles.sh BUILD OUT
# The vehicle classes of the Sedan, BMW E90, ARTcar, G500, Gator, CityBus, Jeep Cherokee and HMMWV models, constructed
# and initialized. OUT holds:
#  - cars3-vehicles.tsv: the descriptions (models-doc.h) of the vehicles and of Sedan_BrakeShafts that the other tables
#    leave out: rust/src/vehicle_models/cars3-vehicles.tsv. The part names are the class names of the compiled
#    subsystems; locations and limits come from the getters. An axle without brakes (the front axle of Gator_Vehicle)
#    has no brake keys. G500_Vehicle.cpp drives the suspension indexes [1, 1]: the description holds [0, 1], one per
#    axle, and a compiled row the compiled value.
#  - vehicles.csv: headerless rows of variant, kind and values (17 digits):
#     0 after Initialize at the origin: axle count, GetMass [kg], GetWheelbase [m], GetMinTurningRadius [m],
#       GetMaxSteeringAngle [rad], the driven axle indexes as compiled (-1 for none), steering link position xyz [m],
#       chassis COM position xyz [m], sum of the masses of all bodies [kg] (GetMass of some suspensions miscounts them)
#     1 wheel: axle, index (0 left, 1 right, 2 outer left, 3 outer right), spindle position xyz [m] of its side, wheel
#       position xyz [m], brake of its side (0 ChBrakeSimple, 1 ChBrakeShafts, -1 none) and its maximum torque [N.m]
#     2 spring and shock: axle, side, 1 if the class getter reads this axle through its own class (else the row comes
#       from the class of the suspension), then GetSpringLength, GetSpringDeformation, GetSpringForce, GetShockLength,
#       GetShockVelocity, GetShockForce, after Initialize at (0, 0, 0.5), with the chassis body rolled by 0.02 rad about
#       the world X axis through its center of mass and turning at 0.3 rad/s about it, and one system update. Length
#       0 stands for a spring or shock that the class of the suspension does not have.
#     3 LogHardpointLocations: axle, name of the PointId, xyz with the offset and unit of the vehicle class (HMMWV:
#       inches). Where the vehicle casts the axle to its own class these are the printed numbers; else the formula of
#       the method over the points of its class. An axle whose class has no such method has no row.
#     4 LogConstraintViolations as DebugLog(OUT_CONSTRAINTS) prints it at the state of kind 2: group (2 * axle + side,
#       then 100 + steering index), label, count of numbers, their first three (0 padded)
#     5 SetInitWheelAngVel({1, 2, 3, 4}) and a forward speed of 2.5 m/s: GetSpindleOmega of both axles, left then right
#       [rad/s], and the forward speed of the chassis [m/s]
#     6 kind 2 of the single wishbones as compiled. ChSingleWishbone.cpp:145-147 leaves the arm axes u = v x up and
#       w = u x v without unit length when the arm is not level, so that its quaternion is not a unit one and the joint
#       and shock points on the arm move away from the hardpoints. For kinds 2 and 4 the arms get unit axes and their
#       joints and shocks are initialized again at the hardpoints.
#     7 body of the vehicle after Initialize at the origin (arms of single wishbones as for kind 2): mass [kg], position
#       xyz [m], inertia tensor about its center in world axes xx, yy, zz, xy, xz, yz [kg.m2]
#     8 tierod of a HMMWV suspension with tierod bodies: axle, getTierodMass [kg], getTierodRadius [m],
#       getTierodInertia [kg.m2]
# Variants (names in the tables): 0 Sedan_Vehicle, 1 Sedan_Vehicle_Shafts, 2 BMW_E90_Vehicle, 3 ARTcar_Vehicle,
# 4 G500_Vehicle, 5 G500_Vehicle_Shafts, 6 Gator_Vehicle (DrivelineTypeWV::SIMPLE), 7 Gator_Vehicle_Shafts,
# 8 Gator_Vehicle_RWD, 9 Gator_Vehicle_RWD_Shafts, 10 CityBus_Vehicle, 11 CityBus_Vehicle_Shafts, 12 Cherokee_Vehicle,
# 13 HMMWV_VehicleFull, 14 HMMWV_VehicleFull_RWD_Shafts_RackPinion, 15 and 16 these two with tierod bodies (_Tierods).
# A suffix names constructor arguments (shaft brakes, rear wheel drive), not another class. The suspensions of 15 and 16
# are the rows of wishbones.tsv with the tierod body of the class. BMW_E90_Vehicle, ARTcar_Vehicle and Cherokee_Vehicle build shaft brakes for every
# brake type.
# The build needs Chrono_vehicle. The vehicles come from its ChronoModels_vehicle library if it has one; else the model
# sources are compiled here. The program reads members without access control.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-cars3-vehicles.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <cxxabi.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <typeinfo>

#include "models-doc.h"
#include "suspension-unit-axes.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeShafts.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChMacPhersonStrut.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChMultiLink.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChRigidPanhardAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSingleWishbone.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSolidAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChToeBarLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChToeBarRigidPanhardAxle.h"
#include "chrono_models/vehicle/artcar/ARTcar_Vehicle.h"
#include "chrono_models/vehicle/bmw/BMW_E90_Vehicle.h"
#include "chrono_models/vehicle/citybus/CityBus_Vehicle.h"
#include "chrono_models/vehicle/gator/Gator_Vehicle.h"
#include "chrono_models/vehicle/gclass/G500_Vehicle.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_VehicleFull.h"
#include "chrono_models/vehicle/hmmwv/suspension/HMMWV_DoubleWishbone.h"
#include "chrono_models/vehicle/jeep/Cherokee_Vehicle.h"
#include "chrono_models/vehicle/sedan/Sedan_BrakeShafts.h"
#include "chrono_models/vehicle/sedan/Sedan_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

static std::ofstream table, csv;

template <class P>
static std::string cls(const std::shared_ptr<P>& p) {
    if (!p)
        throw std::runtime_error("missing part");
    const auto& part = *p;
    int status = 0;
    std::unique_ptr<char, void (*)(void*)> name(abi::__cxa_demangle(typeid(part).name(), nullptr, nullptr, &status),
                                               std::free);
    if (status != 0)
        throw std::runtime_error("demangle failed");
    const std::string s = name.get();
    return s.substr(s.rfind(':') + 1);
}

static void row(int variant, int kind, std::initializer_list<double> values) {
    csv << variant << ',' << kind;
    for (double v : values)
        csv << ',' << v;
    csv << '\n';
}

// The numbers of the lines that `call` prints, each after its label.
template <class F>
static std::vector<std::string> printed(F call) {
    std::stringstream text;
    text.precision(17);
    const auto precision = std::cout.precision(17);
    auto* old = std::cout.rdbuf(text.rdbuf());
    call();
    std::cout.rdbuf(old);
    std::cout.precision(precision);
    std::vector<std::string> lines;
    for (std::string l; std::getline(text, l);)
        if (!l.empty())
            lines.push_back(l);
    return lines;
}

// The steering link of `v` is joined to a body of the suspension `name`.
static bool steered(ChSystem& sys, const ChSteering& steering, const std::string& name) {
    const ChBody* link = steering.GetSteeringLink().get();
    auto in = [&](ChBodyFrame* f) {
        auto* b = dynamic_cast<ChBody*>(f);
        return b && b != link && b->GetName().rfind(name + "_", 0) == 0;
    };
    for (const auto& l : sys.GetLinks()) {
        auto* c = dynamic_cast<ChLink*>(l.get());
        if (c && ((c->GetBody1() == link && in(c->GetBody2())) || (c->GetBody2() == link && in(c->GetBody1()))))
            return true;
    }
    return false;
}

// Whether HMMWV_VehicleFull was constructed with tierod bodies.
static bool tierods(const std::string& model, ChSuspension& s) {
    auto* w = dynamic_cast<ChDoubleWishbone*>(&s);
    return model == "hmmwv" && w && w->UseTierodBodies();
}

// The description of a HMMWV suspension with tierod bodies: the rows of `source` (wishbones.tsv) for its class, and
// the body before the points of the tierod.
static void with_tierods(const std::string& source, const std::string& name, ChDoubleWishbone& w) {
    const std::string from = "hmmwv\t" + name + "\t";
    std::ifstream in(source);
    int bodies = 0;
    for (std::string line; std::getline(in, line);) {
        if (line.rfind(from, 0) != 0)
            continue;
        std::string rest = line.substr(from.size());
        if (rest.rfind("Name\t", 0) == 0)
            rest += "_Tierods";
        if (rest.rfind("Tierod|Location Chassis", 0) == 0) {
            Doc d;
            d.vehicle = "hmmwv";
            d.name = name + "_Tierods";
            d.n("Tierod|Mass", w.getTierodMass());
            d.n("Tierod|Radius", w.getTierodRadius());
            d.v3("Tierod|Inertia", w.getTierodInertia());
            d.tsv(table);
            bodies++;
        }
        table << "hmmwv\t" << name << "_Tierods\t" << rest << '\n';
    }
    if (bodies != 1)
        throw std::runtime_error("no rows of " + name);
}

static void describe(const std::string& model, const std::string& name, ChWheeledVehicle& v) {
    Doc d;
    modeldoc::header(d, model, name, "Vehicle", "WheeledVehicle");
    d.s("Chassis|Input File", cls(v.GetChassis()));
    const auto& axles = v.GetAxles();
    for (size_t i = 0; i < axles.size(); i++) {
        const auto& a = *axles[i];
        const std::string k = "Axles[" + std::to_string(i) + "]|";
        d.s(k + "Suspension Input File", cls(a.m_suspension) + (tierods(model, *a.m_suspension) ? "_Tierods" : ""));
        d.v3(k + "Suspension Location", a.m_suspension->GetRelPosition());
        if (steered(*v.GetSystem(), *v.GetSteering(0), a.m_suspension->GetName()))
            d.n(k + "Steering Index", 0);
        if (a.m_antirollbar) {
            d.s(k + "Antirollbar Input File", cls(a.m_antirollbar));
            d.v3(k + "Antirollbar Location", a.m_antirollbar->m_rel_loc);
        }
        const auto& w = a.GetWheels();
        if (w.size() == 4) {
            d.n(k + "Wheel Separation", w[2]->m_offset - w[0]->m_offset);
            const char* keys[] = {"Left Inside", "Right Inside", "Left Outside", "Right Outside"};
            for (int j = 0; j < 4; j++)
                d.s(k + keys[j] + " Wheel Input File", cls(w[j]));
        } else {
            d.s(k + "Left Wheel Input File", cls(w[0]));
            d.s(k + "Right Wheel Input File", cls(w[1]));
        }
        if (a.m_brake_left) {
            d.s(k + "Left Brake Input File", cls(a.m_brake_left));
            d.s(k + "Right Brake Input File", cls(a.m_brake_right));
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
    std::vector<double> compiled(driven.begin(), driven.end());
    if (compiled.size() == 2 && compiled[0] == compiled[1]) {
        d.v("Driveline|Suspension Indexes", {0, 1});
        d.compiled("Driveline|Suspension Indexes", 'v', compiled);
    } else {
        d.v("Driveline|Suspension Indexes", compiled);
    }
    d.tsv(table);
}

static void assembled(int variant, ChWheeledVehicle& v) {
    const auto& driven = v.GetDriveline()->GetDrivenAxleIndexes();
    const auto s = v.GetSteering(0)->GetSteeringLink()->GetPos();
    const auto c = v.GetChassisBody()->GetPos();
    double bodies = 0;
    for (const auto& b : v.GetSystem()->GetBodies())
        bodies += b->GetMass();
    row(variant, 0, {(double)v.GetNumberAxles(), v.GetMass(), v.GetWheelbase(), v.GetMinTurningRadius(), v.GetMaxSteeringAngle(),
                     (double)driven[0], driven.size() > 1 ? (double)driven[1] : -1, s.x(), s.y(), s.z(), c.x(), c.y(), c.z(), bodies});
    for (size_t i = 0; i < v.GetAxles().size(); i++) {
        const auto& a = *v.GetAxle((int)i);
        for (size_t j = 0; j < a.GetWheels().size(); j++) {
            const auto& w = a.GetWheels()[j];
            const auto side = w->GetSide();
            const auto p = v.GetSpindlePos((int)i, side), r = w->GetPos();
            auto brake = side == LEFT ? a.m_brake_left : a.m_brake_right;
            double kind = -1, torque = 0;
            if (auto b = std::dynamic_pointer_cast<ChBrakeSimple>(brake)) {
                kind = 0;
                torque = b->GetMaxBrakingTorque();
            } else if (auto b = std::dynamic_pointer_cast<ChBrakeShafts>(brake)) {
                kind = 1;
                torque = b->GetMaxBrakingTorque();
            }
            row(variant, 1, {(double)i, (double)j, p.x(), p.y(), p.z(), r.x(), r.y(), r.z(), kind, torque});
        }
    }
}

using Six = std::array<double, 6>;

// The six numbers of a suspension through its own class.
template <class S>
static bool through(ChSuspension& susp, VehicleSide side, Six& out) {
    auto* s = dynamic_cast<S*>(&susp);
    if (s)
        out = {s->GetSpringLength(side), s->GetSpringDeformation(side), s->GetSpringForce(side),
               s->GetShockLength(side),  s->GetShockVelocity(side),     s->GetShockForce(side)};
    return s != nullptr;
}

template <class S>
static bool points(int variant, int axle, ChSuspension& susp, const std::vector<std::string>& names, bool cast,
                   ChVector3d ref, bool inches) {
    auto* s = dynamic_cast<S*>(&susp);
    if (!s)
        return false;
    if (names.size() != (size_t)S::NUM_POINTS)
        throw std::runtime_error("point names");
    // ChSolidAxle::LogHardpointLocations has 18 names for its 21 points: its own formula stands for its text.
    const bool print = cast && !std::is_same<S, ChSolidAxle>::value;
    const auto lines = print ? printed([&] { s->LogHardpointLocations(ref, inches); }) : std::vector<std::string>();
    const double unit = inches ? 1 / 0.0254 : 1.0;
    for (int i = 0; i < S::NUM_POINTS; i++) {
        ChVector3d p = ref + unit * s->getLocation(static_cast<typename S::PointId>(i));
        if (print) {
            std::stringstream in(lines.at(i).substr(lines[i].find_first_of(" ", lines[i].find_first_not_of(" "))));
            in >> p.x() >> p.y() >> p.z();
            if (!in)
                throw std::runtime_error("hardpoint line");
        }
        csv << variant << ",3," << axle << ',' << names[i] << ',' << p.x() << ',' << p.y() << ',' << p.z() << '\n';
    }
    return true;
}

static void hardpoints(int variant, int axle, ChSuspension& s, bool cast, ChVector3d ref, bool inches) {
    const std::vector<std::string> wishbone = {"SPINDLE", "UPRIGHT", "UCA_F",   "UCA_B",   "UCA_U",    "UCA_CM",   "LCA_F",    "LCA_B",
                                               "LCA_U",   "LCA_CM",  "SHOCK_C", "SHOCK_A", "SPRING_C", "SPRING_A", "TIEROD_C", "TIEROD_U"},
                                   strut = {"SPINDLE", "UPRIGHT", "LCA_F",    "LCA_B",    "LCA_U",    "LCA_CM",
                                            "SHOCK_C", "SHOCK_U", "SPRING_C", "SPRING_U", "TIEROD_C", "TIEROD_U"},
                                   multi = {"SPINDLE", "UPRIGHT", "UA_F",  "UA_B",    "UA_U",    "UA_CM",    "LAT_C",    "LAT_U",    "LAT_CM",
                                            "TL_C",    "TL_U",    "TL_CM", "SHOCK_C", "SHOCK_L", "SPRING_C", "SPRING_L", "TIEROD_C", "TIEROD_U"},
                                   single = {"SPINDLE", "UPRIGHT", "CA_C", "CA_U", "CA_CM", "STRUT_C", "STRUT_A", "TIEROD_C", "TIEROD_U"},
                                   solid = {"SHOCK_A",    "SHOCK_C",  "KNUCKLE_L", "KNUCKLE_U", "LL_A",     "LL_C",
                                            "UL_A",       "UL_C",     "SPRING_A",  "SPRING_C",  "TIEROD_K", "SPINDLE",
                                            "KNUCKLE_CM", "LL_CM",    "UL_CM",     "BELLCRANK_TIEROD", "BELLCRANK_AXLE", "BELLCRANK_DRAGLINK",
                                            "DRAGLINK_C", "TRACKBAR_A", "TRACKBAR_C"},
                                   leaf = {"SHOCK_A", "SHOCK_C", "SPRING_A", "SPRING_C", "SPINDLE"},
                                   toe_leaf = {"SHOCK_A",  "SHOCK_C",  "KNUCKLE_L", "KNUCKLE_U",  "KNUCKLE_DRL", "SPRING_A",
                                               "SPRING_C", "TIEROD_K", "SPINDLE",   "KNUCKLE_CM", "DRAGLINK_C"},
                                   panhard = {"SHOCK_A", "SHOCK_C", "SPRING_A", "SPRING_C", "SPINDLE", "PANHARD_A", "PANHARD_C", "ANTIROLL_A", "ANTIROLL_C"},
                                   toe_panhard = {"SHOCK_A",  "SHOCK_C", "KNUCKLE_L",  "KNUCKLE_U",  "KNUCKLE_DRL", "SPRING_A",  "SPRING_C",  "TIEROD_K",
                                                  "SPINDLE",  "KNUCKLE_CM", "DRAGLINK_C", "PANHARD_A",   "PANHARD_C", "ANTIROLL_A", "ANTIROLL_C"};
    points<ChDoubleWishbone>(variant, axle, s, wishbone, cast, ref, inches) || points<ChMacPhersonStrut>(variant, axle, s, strut, cast, ref, inches) ||
        points<ChMultiLink>(variant, axle, s, multi, cast, ref, inches) || points<ChSingleWishbone>(variant, axle, s, single, cast, ref, inches) ||
        points<ChSolidAxle>(variant, axle, s, solid, cast, ref, inches) || points<ChLeafspringAxle>(variant, axle, s, leaf, cast, ref, inches) ||
        points<ChToeBarLeafspringAxle>(variant, axle, s, toe_leaf, cast, ref, inches) ||
        points<ChRigidPanhardAxle>(variant, axle, s, panhard, cast, ref, inches) ||
        points<ChToeBarRigidPanhardAxle>(variant, axle, s, toe_panhard, cast, ref, inches);
}

// Whether the vehicle has GetSpringForce and its companions (Gator_Vehicle does not).
template <class V, class = void>
struct has_spring : std::false_type {};
template <class V>
struct has_spring<V, std::void_t<decltype(std::declval<V>().GetSpringForce(0, LEFT))>> : std::true_type {};

// The rows of a vehicle; `own` tells for each axle whether the getters of the vehicle cast it to its own class.
template <class V, class Make>
static void record(int variant, const std::string& model, const std::string& name, bool describe_it, std::array<bool, 2> own, Make make) {
    {
        std::unique_ptr<V> v = make();
        v->Initialize(ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT));
        if (describe_it)
            describe(model, name, *v);
        assembled(variant, *v);
        for (int a = 0; a < 2; a++) {
            auto& s = *v->GetAxle(a)->m_suspension;
            unit_arms(s, *v->GetChassis(), s.GetRelPosition());
        }
        for (const auto& b : v->GetSystem()->GetBodies()) {
            const ChMatrix33<> rot(b->GetRot());
            const ChMatrix33<> t = rot * b->GetInertia() * rot.transpose();
            const auto p = b->GetPos();
            row(variant, 7, {b->GetMass(), p.x(), p.y(), p.z(), t(0, 0), t(1, 1), t(2, 2), t(0, 1), t(0, 2), t(1, 2)});
        }
        const bool hmmwv = model == "hmmwv";
        for (int a = 0; a < 2; a++)
            if (auto& s = *v->GetAxle(a)->m_suspension; tierods(model, s)) {
                auto& w = dynamic_cast<ChDoubleWishbone&>(s);
                const auto j = w.getTierodInertia();
                row(variant, 8, {(double)a, w.getTierodMass(), w.getTierodRadius(), j.x(), j.y(), j.z()});
            }
        for (int a = 0; a < 2; a++)
            hardpoints(variant, a, *v->GetAxle(a)->m_suspension, own[a],
                       hmmwv ? ChVector3d(a == 0 ? -37.78 : -170.77, 0, 30.77) : ChVector3d(0, 0, 0), hmmwv);
    }
    for (bool raw : {false, true}) {
        std::unique_ptr<V> v = make();
        v->Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
        if (!raw)
            for (int a = 0; a < 2; a++) {
                auto& s = *v->GetAxle(a)->m_suspension;
                unit_arms(s, *v->GetChassis(), ChVector3d(0, 0, 0.5) + s.GetRelPosition());
            }
        auto b = v->GetChassisBody();
        b->SetRot(QuatFromAngleX(0.02) * b->GetRot());
        b->SetAngVelParent(ChVector3d(0.3, 0, 0));
        v->GetSystem()->Update(0.0, UpdateFlags::UPDATE_ALL);
        for (int a = 0; a < 2; a++)
            for (auto side : {LEFT, RIGHT}) {
                Six x;
                auto& s = *v->GetAxle(a)->m_suspension;
                if (auto* single = dynamic_cast<ChSingleWishbone*>(&s))
                    x = {0, 0, 0, single->GetShockLength(side), single->GetShockVelocity(side), single->GetShockForce(side)};
                else if (!(through<ChDoubleWishbone>(s, side, x) || through<ChMacPhersonStrut>(s, side, x) || through<ChMultiLink>(s, side, x) ||
                           through<ChSolidAxle>(s, side, x) || through<ChLeafspringAxle>(s, side, x) || through<ChToeBarLeafspringAxle>(s, side, x) ||
                           through<ChRigidPanhardAxle>(s, side, x) || through<ChToeBarRigidPanhardAxle>(s, side, x)))
                    x.fill(0);
                if (own[a]) {
                    if constexpr (has_spring<V>::value) {
                        x[0] = v->GetSpringLength(a, side);
                        x[1] = v->GetSpringDeformation(a, side);
                        x[2] = v->GetSpringForce(a, side);
                    }
                    x[3] = v->GetShockLength(a, side);
                    x[4] = v->GetShockVelocity(a, side);
                    x[5] = v->GetShockForce(a, side);
                }
                if (raw && !dynamic_cast<ChSingleWishbone*>(&s))
                    continue;
                row(variant, raw ? 6 : 2, {(double)a, (double)side, (double)own[a], x[0], x[1], x[2], x[3], x[4], x[5]});
            }
        if (raw)
            break;
        int group = -1;
        for (const auto& l : printed([&] { v->DebugLog(OUT_CONSTRAINTS); })) {
            if (l.rfind("---- AXLE ", 0) == 0) {
                group = 2 * std::stoi(l.substr(10)) + (l.find(" RIGHT ") != std::string::npos);
                continue;
            }
            if (l.rfind("---- STEERING subsystem ", 0) == 0) {
                group = 100 + std::stoi(l.substr(24));
                continue;
            }
            // A label of words with single blanks, then the numbers after two blanks.
            const size_t end = l.find("  ");
            if (end == 0 || end == std::string::npos)
                continue;
            std::stringstream in(l.substr(end));
            std::vector<double> x;
            for (double c; in >> c;)
                x.push_back(c);
            const size_t count = x.size();
            x.resize(std::max<size_t>(count, 3), 0);
            csv << variant << ",4," << group << ',' << l.substr(0, end) << ',' << count << ',' << x[0] << ',' << x[1] << ',' << x[2] << '\n';
        }
    }
    {
        std::unique_ptr<V> v = make();
        v->SetInitWheelAngVel({1, 2, 3, 4});
        v->Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 2.5);
        row(variant, 5, {v->GetSpindleOmega(0, LEFT), v->GetSpindleOmega(0, RIGHT), v->GetSpindleOmega(1, LEFT), v->GetSpindleOmega(1, RIGHT),
                         v->GetChassis()->GetSpeed()});
    }
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    table.open(dir + "/cars3-vehicles.tsv");
    csv.open(dir + "/vehicles.csv");
    csv << std::setprecision(17);
    const auto nsc = ChContactMethod::NSC;
    const auto none = CollisionType::NONE;
    {
        sedan::Sedan_BrakeShafts b("brake");
        Doc d;
        modeldoc::header(d, "sedan", "Sedan_BrakeShafts", "Brake", "BrakeShafts");
        d.n("Maximum Torque", b.GetMaxBrakingTorque());
        d.n("Shaft Inertia", b.GetShaftInertia());
        d.tsv(table);
    }
    int k = 0;
    const char* suffix[] = {"", "_Shafts"};
    for (auto brake : {BrakeType::SIMPLE, BrakeType::SHAFTS})
        record<sedan::Sedan_Vehicle>(k++, "sedan", std::string("Sedan_Vehicle") + suffix[brake == BrakeType::SHAFTS], true, {true, false},
                                     [&] { return std::make_unique<sedan::Sedan_Vehicle>(false, brake, nsc, none); });
    record<bmw::BMW_E90_Vehicle>(k++, "bmw", "BMW_E90_Vehicle", true, {false, true},
                                 [&] { return std::make_unique<bmw::BMW_E90_Vehicle>(false, BrakeType::SIMPLE, nsc, none); });
    record<artcar::ARTcar_Vehicle>(k++, "artcar", "ARTcar_Vehicle", true, {true, true},
                                   [&] { return std::make_unique<artcar::ARTcar_Vehicle>(false, nsc, none); });
    record<gclass::G500_Vehicle>(k++, "gclass", "G500_Vehicle", true, {true, false}, [&] {
        return std::make_unique<gclass::G500_Vehicle>(false, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, nsc, none);
    });
    record<gclass::G500_Vehicle>(k++, "gclass", "G500_Vehicle_Shafts", true, {true, false}, [&] {
        return std::make_unique<gclass::G500_Vehicle>(false, BrakeType::SHAFTS, SteeringTypeWV::PITMAN_ARM, nsc, none);
    });
    for (auto drive : {DrivelineTypeWV::SIMPLE, DrivelineTypeWV::RWD})
        for (auto brake : {BrakeType::SIMPLE, BrakeType::SHAFTS}) {
            const std::string name = std::string("Gator_Vehicle") + (drive == DrivelineTypeWV::RWD ? "_RWD" : "") +
                                     (brake == BrakeType::SHAFTS ? "_Shafts" : "");
            record<gator::Gator_Vehicle>(k++, "gator", name, true, {true, false},
                                         [&] { return std::make_unique<gator::Gator_Vehicle>(false, drive, brake, nsc, none); });
        }
    for (auto brake : {BrakeType::SIMPLE, BrakeType::SHAFTS})
        record<citybus::CityBus_Vehicle>(k++, "citybus", brake == BrakeType::SHAFTS ? "CityBus_Vehicle_Shafts" : "CityBus_Vehicle",
                                         brake == BrakeType::SHAFTS, {false, false},
                                         [&] { return std::make_unique<citybus::CityBus_Vehicle>(false, brake, nsc, none); });
    record<jeep::Cherokee_Vehicle>(k++, "jeep", "Cherokee_Vehicle", false, {true, true},
                                   [&] { return std::make_unique<jeep::Cherokee_Vehicle>(false, BrakeType::SHAFTS, nsc, none); });
    record<hmmwv::HMMWV_VehicleFull>(k++, "hmmwv", "HMMWV_VehicleFull", false, {true, true}, [&] {
        return std::make_unique<hmmwv::HMMWV_VehicleFull>(false, DrivelineTypeWV::AWD, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, false,
                                                          false, nsc, none);
    });
    record<hmmwv::HMMWV_VehicleFull>(k++, "hmmwv", "HMMWV_VehicleFull_RWD_Shafts_RackPinion", false, {true, true}, [&] {
        return std::make_unique<hmmwv::HMMWV_VehicleFull>(false, DrivelineTypeWV::RWD, BrakeType::SHAFTS, SteeringTypeWV::RACK_PINION, false,
                                                          false, nsc, none);
    });
    {
        hmmwv::HMMWV_DoubleWishboneFront front("front", true);
        hmmwv::HMMWV_DoubleWishboneRear rear("rear", true);
        with_tierods(argv[2], "HMMWV_DoubleWishboneFront", front);
        with_tierods(argv[2], "HMMWV_DoubleWishboneRear", rear);
    }
    record<hmmwv::HMMWV_VehicleFull>(k++, "hmmwv", "HMMWV_VehicleFull_Tierods", true, {true, true}, [&] {
        return std::make_unique<hmmwv::HMMWV_VehicleFull>(false, DrivelineTypeWV::AWD, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, true,
                                                          false, nsc, none);
    });
    record<hmmwv::HMMWV_VehicleFull>(k++, "hmmwv", "HMMWV_VehicleFull_RWD_Shafts_RackPinion_Tierods", true, {true, true}, [&] {
        return std::make_unique<hmmwv::HMMWV_VehicleFull>(false, DrivelineTypeWV::RWD, BrakeType::SHAFTS, SteeringTypeWV::RACK_PINION, true,
                                                          false, nsc, none);
    });
    if (!table || !csv)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -I"$here" -I"$root/src"
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
sources=("$tmp/main.cpp")
libraries=(-lChrono_vehicle -lChrono_core -ldl)
if [ -e "$build/lib/libChronoModels_vehicle.so" ]; then
    libraries=(-lChronoModels_vehicle "${libraries[@]}")
else
    flags+=(-DCH_API_COMPILE_MODELS)
    while IFS= read -r file; do sources+=("$file"); done < <(
        find "$models"/{sedan,bmw,artcar,gclass,gator,citybus,jeep,hmmwv} -name '*_*.cpp' ! -name '*AIDriver*' | sort)
fi
printf '%s\n' "${sources[@]}" |
    xargs -P 4 -I{} sh -c 'out=$1/$(basename "$2" .cpp).o; shift 2; exec "$@" -o "$out"' _ "$tmp" {} \
        "${CXX:-$compiler}" "${flags[@]}" -c {}
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" "${libraries[@]}" -o "$tmp/reference"
"$tmp/reference" "$out" "$here/../../../rust/src/vehicle_models/wishbones.tsv" > "$tmp/log"
