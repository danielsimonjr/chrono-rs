#!/usr/bin/env bash
# Usage: bash models-tracked.sh BUILD OUT
# Reads the tracked vehicle model classes of chrono_models/vehicle (M113 and Marder: sprockets, idlers, idler and
# road wheels, support rollers, suspensions, track shoes, brakes, drivelines, chassis, track assemblies and
# vehicles) and writes into OUT:
#  - tracked.tsv: their parameters, as the JSON keys of the templates SprocketSinglePin, SprocketDoublePin,
#    SprocketBand, TranslationalIdler, DoubleTrackWheel, TranslationalDamperSuspension, TrackShoeSinglePin,
#    TrackShoeDoublePin, TrackShoeBandBushing, TrackShoeBandANCF, TrackBrakeSimple, TrackBrakeShafts, SimpleTrackDriveline,
#    TrackDrivelineBDS, RigidChassis, TrackAssemblySinglePin, TrackAssemblyDoublePin, TrackAssemblyBandBushing,
#    TrackAssemblyBandANCF and TrackedVehicle (see models-doc.h for the columns). An "Input File" names the description of a part by its
#    class name. Force laws that the classes write as functors are sampled and written as the linear coefficients
#    of the template; a functor that is not linear stops the generator. This is
#    rust/src/vehicle_models/tracked.tsv.
#  - tracked.csv: one row per description, from the getters of the class: description index, group, then
#      group 0 shoe, 1 sprocket, 2 assembly, 3 brake: the numbers of track-parts.sh for that group;
#      group 4 wheel: mass, inertia xyz, radius, width, gap, then the contact material (friction, restitution,
#        normal stiffness, normal damping, as floats);
#      group 5 idler: carrier mass, inertia xyz, visualization radius, pitch angle, the points CARRIER (COM),
#        CARRIER_WHEEL, CARRIER_CHASSIS, TSDA_CARRIER and TSDA_CHASSIS, free length, then the tensioner force of
#        the class functor at the lengths free length + (-0.1, 0, 0.05) and rates (-1, 0, 2), length first;
#      group 6 suspension: arm mass, inertia xyz, visualization radius, rest angle, the points ARM (COM), ARM_CHASSIS,
#        ARM_WHEEL, SHOCK_C and SHOCK_A, then the spring torque at the angles (-0.3, 0, 0.2) and rates (-1, 0, 2),
#        angle first, then the shock force at the rates (-0.5, 0, 0.8);
#      group 7 driveline: the numbers of TrackDriveline::to_numbers (kind 0 simple with the bias, 1 BDS with
#        driveshaft and box inertias, conical gear ratio and locking limit);
#      group 8 chassis: mass, COM xyz, inertia about the COM (3x3 by rows), driver position xyz and rotation wxyz;
#      group 9 vehicle: the left and right track offsets along Y read after Initialize, the chassis mass, then per
#        side the shoe count, the sprocket gear position xyz and the idler wheel position xyz after Initialize at
#        the origin;
#      group 10 layers of the ANCF assembly described last: density, E, nu and G (xyz each) of the rubber and of the
#        steel, the three fibre angles, the structural damping, the contact material of the web (friction,
#        restitution, normal stiffness, normal damping, as floats) and the contact surface (0 nodes, 1 triangles).
#  - shoes.csv: the shoe bodies of M113_Vehicle_SinglePin after Initialize at the origin: side (0 left, 1 right),
#    shoe index, position xyz [m] and rotation e0..e3.
#  - bodies.csv: every body of the four vehicles (M113_Vehicle_SinglePin, _DoublePin, _BandBushing, Marder_Vehicle,
#    vehicle index 0 to 3) after Initialize at the origin: vehicle, side (-1 chassis, 0 left, 1 right), kind (0 chassis,
#    1 sprocket gear, 2 idler carrier, 3 idler wheel, 4 suspension arm, 5 road wheel, 6 roller, 7 shoe, 8 left and
#    9 right double-pin connector, 10 band web segment), index (a web segment: shoe index * 1000 + segment), mass [kg],
#    centre of mass xyz [m], reference frame position xyz [m] and rotation e0..e3.
#  - roundtrip.csv: per description, the largest difference, relative to max(1, |value|), between the numbers of
#    the class and those of the C++ JSON template built from the description (vehicles: the parts that the file
#    constructor reads; the vehicle row compares the TrackedVehicle built from the description, initialized at the
#    origin as the class).
# The build needs Chrono_vehicle; the model sources are compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-tracked.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include "models-doc.h"

#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/tracked_vehicle/brake/TrackBrakeShafts.h"
#include "chrono_vehicle/tracked_vehicle/brake/TrackBrakeSimple.h"
#include "chrono_vehicle/tracked_vehicle/driveline/SimpleTrackDriveline.h"
#include "chrono_vehicle/tracked_vehicle/driveline/TrackDrivelineBDS.h"
#include "chrono_vehicle/tracked_vehicle/idler/TranslationalIdler.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketBand.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketDoublePin.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketSinglePin.h"
#include "chrono_vehicle/tracked_vehicle/suspension/TranslationalDamperSuspension.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyBandANCF.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyBandBushing.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyDoublePin.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblySinglePin.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandANCF.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandBushing.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeDoublePin.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeSinglePin.h"
#include "chrono_vehicle/tracked_vehicle/track_wheel/DoubleTrackWheel.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"
#include "chrono_models/vehicle/m113/M113_BrakeShafts.h"
#include "chrono_models/vehicle/m113/M113_BrakeSimple.h"
#include "chrono_models/vehicle/m113/M113_Chassis.h"
#include "chrono_models/vehicle/m113/M113_Vehicle.h"
#include "chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblyDoublePin.h"
#include "chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblySinglePin.h"
#include "chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblyBandANCF.h"
#include "chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblyBandBushing.h"
#include "chrono_models/vehicle/marder/Marder_TrackAssemblySinglePin.h"
#include "chrono_models/vehicle/m113/driveline/M113_DrivelineBDS.h"
#include "chrono_models/vehicle/m113/driveline/M113_SimpleDriveline.h"
#include "chrono_models/vehicle/marder/Marder_BrakeShafts.h"
#include "chrono_models/vehicle/marder/Marder_BrakeSimple.h"
#include "chrono_models/vehicle/marder/Marder_Chassis.h"
#include "chrono_models/vehicle/marder/Marder_SimpleDriveline.h"
#include "chrono_models/vehicle/marder/Marder_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;
using Values = std::vector<double>;

static void put3(Values& v, const ChVector3d& x) { v.insert(v.end(), {x.x(), x.y(), x.z()}); }
static void put_mat(Values& v, const ChContactMaterialData& m) { v.insert(v.end(), {m.mu, m.cr, m.kn, m.gn}); }

static void material(Doc& d, const std::string& p, const ChContactMaterialData& m) {
    d.n(p + "|Coefficient of Friction", m.mu);
    d.n(p + "|Coefficient of Restitution", m.cr);
    d.n(p + "|Properties|Young Modulus", m.Y);
    d.n(p + "|Properties|Poisson Ratio", m.nu);
    d.n(p + "|Coefficients|Normal Stiffness", m.kn);
    d.n(p + "|Coefficients|Normal Damping", m.gn);
    d.n(p + "|Coefficients|Tangential Stiffness", m.kt);
    d.n(p + "|Coefficients|Tangential Damping", m.gt);
}

// The data of a material that a part creates in CreateContactMaterial, read back from its SMC material.
static ChContactMaterialData smc_data(const std::shared_ptr<ChContactMaterial>& m) {
    auto s = std::dynamic_pointer_cast<ChContactMaterialSMC>(m);
    if (!s)
        throw std::runtime_error("no SMC contact material");
    ChContactMaterialData d;
    d.mu = s->GetSlidingFriction();
    d.cr = s->GetRestitution();
    d.Y = s->GetYoungModulus();
    d.nu = s->GetPoissonRatio();
    d.kn = s->GetKn();
    d.gn = s->GetGn();
    d.kt = s->GetKt();
    d.gt = s->GetGt();
    if (s->GetStaticFriction() != d.mu)
        throw std::runtime_error("static and sliding friction differ");
    return d;
}

static void bushing(Doc& d, const std::string& p, const ChJoint::BushingData& b) {
    d.n(p + "|Stiffness Linear", b.K_lin);
    d.n(p + "|Damping Linear", b.D_lin);
    d.n(p + "|Stiffness Rotational", b.K_rot);
    d.n(p + "|Damping Rotational", b.D_rot);
    d.n(p + "|DOF|Stiffness Linear", b.K_lin_dof);
    d.n(p + "|DOF|Damping Linear", b.D_lin_dof);
    d.n(p + "|DOF|Stiffness Rotational", b.K_rot_dof);
    d.n(p + "|DOF|Damping Rotational", b.D_rot_dof);
}

// Coefficients (f, k, c) of a law f - k x - c v, sampled from x = v = 0; a law of another form stops the generator.
static std::array<double, 3> linear(const std::function<double(double, double)>& law, const std::string& what) {
    const double f = law(0, 0), k = f - law(1, 0), c = f - law(0, 1);
    for (double x : {-0.7, 0.3, 2.0})
        for (double v : {-1.5, 0.4})
            if (std::abs(law(x, v) - (f - k * x - c * v)) > 1e-9 * std::max({1.0, std::abs(f), std::abs(k), std::abs(c)}))
                throw std::runtime_error(what + " is not linear");
    return {f, k, c};
}

// ---- sprockets
static Values sprocket_values(ChSprocket& s, int kind, const ChContactMaterialData& m) {
    Values v{double(kind), double(s.GetNumTeeth()), s.GetGearMass()};
    put3(v, s.GetGearInertia());
    v.insert(v.end(), {s.GetAxleInertia(), s.GetSeparation(), s.GetLateralBacklash()});
    put_mat(v, m);
    if (auto p = dynamic_cast<ChSprocketSinglePin*>(&s))
        v.insert(v.end(), {p->GetAddendumRadius(), p->GetArcRadius(), p->GetAssemblyRadius(), p->GetArcCentersRadius(), 0});
    else if (auto p = dynamic_cast<ChSprocketDoublePin*>(&s))
        v.insert(v.end(), {p->GetAddendumRadius(), p->GetArcRadius(), p->GetAssemblyRadius(), p->GetArcCenterHeight(),
                           p->GetArcCenterOffset()});
    else if (auto p = dynamic_cast<ChSprocketBand*>(&s))
        v.insert(v.end(), {p->GetAddendumRadius(), p->GetArcRadius(), p->GetAssemblyRadius(), p->GetOuterRadius(),
                           p->GetBaseWidth(), p->GetTipWidth(), p->GetToothDepth()});
    return v;
}

static ChContactMaterialData sprocket_material(ChSprocket& s) {
    s.CreateContactMaterial(ChContactMethod::SMC);
    return smc_data(s.m_material);
}

static Doc sprocket_doc(const std::string& vehicle, const std::string& name, ChSprocket& s, int kind) {
    Doc d;
    const char* templ[] = {"SprocketSinglePin", "SprocketDoublePin", "SprocketBand"};
    modeldoc::header(d, vehicle, name, "Sprocket", templ[kind]);
    d.n("Number Teeth", s.GetNumTeeth());
    d.n("Gear Mass", s.GetGearMass());
    d.v3("Gear Inertia", s.GetGearInertia());
    d.n("Axle Inertia", s.GetAxleInertia());
    d.n("Gear Separation", s.GetSeparation());
    d.n("Lateral Backlash", s.GetLateralBacklash());
    if (auto p = dynamic_cast<ChSprocketSinglePin*>(&s)) {
        d.n("Profile|Addendum Radius", p->GetAddendumRadius());
        d.n("Profile|Arc Radius", p->GetArcRadius());
        d.n("Profile|Arc Centers Radius", p->GetArcCentersRadius());
        d.n("Profile|Assembly Radius", p->GetAssemblyRadius());
    } else if (auto p = dynamic_cast<ChSprocketDoublePin*>(&s)) {
        d.n("Profile|Addendum Radius", p->GetAddendumRadius());
        d.n("Profile|Arc Radius", p->GetArcRadius());
        d.n("Profile|Assembly Radius", p->GetAssemblyRadius());
        d.n("Profile|Arc Center Height", p->GetArcCenterHeight());
        d.n("Profile|Arc Center Offset", p->GetArcCenterOffset());
    } else if (auto p = dynamic_cast<ChSprocketBand*>(&s)) {
        d.n("Profile|Outer Radius", p->GetOuterRadius());
        d.n("Profile|Base Width", p->GetBaseWidth());
        d.n("Profile|Tip Width", p->GetTipWidth());
        d.n("Profile|Tooth Depth", p->GetToothDepth());
        d.n("Profile|Arc Radius", p->GetArcRadius());
        d.n("Profile|Assembly Radius", p->GetAssemblyRadius());
        d.n("Profile|Addendum Radius", p->GetAddendumRadius());
    }
    material(d, "Contact Material", sprocket_material(s));
    return d;
}

// ---- track wheels (idler wheels, road wheels, support rollers)
static Values wheel_values(ChDoubleTrackWheel& w) {
    Values v{w.GetMass()};
    put3(v, w.GetInertia());
    v.insert(v.end(), {w.GetRadius(), w.GetWidth(), w.GetGap()});
    w.CreateContactMaterial(ChContactMethod::SMC);
    put_mat(v, smc_data(w.m_material));
    return v;
}

static Doc wheel_doc(const std::string& vehicle, const std::string& name, ChDoubleTrackWheel& w) {
    Doc d;
    modeldoc::header(d, vehicle, name, "TrackWheel", "DoubleTrackWheel");
    d.n("Wheel|Radius", w.GetRadius());
    d.n("Wheel|Width", w.GetWidth());
    d.n("Wheel|Gap", w.GetGap());
    d.n("Wheel|Mass", w.GetMass());
    d.v3("Wheel|Inertia", w.GetInertia());
    w.CreateContactMaterial(ChContactMethod::SMC);
    material(d, "Contact Material", smc_data(w.m_material));
    return d;
}

// ---- idlers
static double tension(ChTranslationalIdler& i, double length, double rate) {
    ChLinkTSDA link;
    return i.GetTensionerForceCallback()->evaluate(0, i.GetTensionerFreeLength(), length, rate, link);
}

static Values idler_values(ChTranslationalIdler& i) {
    Values v{i.GetCarrierMass()};
    put3(v, i.GetCarrierInertia());
    v.insert(v.end(), {i.GetCarrierVisRadius(), i.GetPrismaticPitchAngle()});
    for (auto p : {ChTranslationalIdler::CARRIER, ChTranslationalIdler::CARRIER_WHEEL, ChTranslationalIdler::CARRIER_CHASSIS,
                   ChTranslationalIdler::TSDA_CARRIER, ChTranslationalIdler::TSDA_CHASSIS})
        put3(v, i.GetLocation(p));
    const double l0 = i.GetTensionerFreeLength();
    v.push_back(l0);
    for (double dl : {-0.1, 0.0, 0.05})
        for (double rate : {-1.0, 0.0, 2.0})
            v.push_back(tension(i, l0 + dl, rate));
    return v;
}

static Doc idler_doc(const std::string& vehicle, const std::string& name, ChTranslationalIdler& i, const std::string& wheel) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Idler", "TranslationalIdler");
    d.n("Carrier|Mass", i.GetCarrierMass());
    d.v3("Carrier|COM", i.GetLocation(ChTranslationalIdler::CARRIER));
    d.v3("Carrier|Inertia", i.GetCarrierInertia());
    d.v3("Carrier|Location Wheel", i.GetLocation(ChTranslationalIdler::CARRIER_WHEEL));
    d.v3("Carrier|Location Chassis", i.GetLocation(ChTranslationalIdler::CARRIER_CHASSIS));
    d.n("Carrier|Visualization Radius", i.GetCarrierVisRadius());
    d.n("Carrier|Pitch Angle", i.GetPrismaticPitchAngle());
    const double l0 = i.GetTensionerFreeLength();
    const auto law = linear([&](double x, double v) { return tension(i, l0 + x, v); }, name + " tensioner");
    d.v3("Tensioner|Location Carrier", i.GetLocation(ChTranslationalIdler::TSDA_CARRIER));
    d.v3("Tensioner|Location Chassis", i.GetLocation(ChTranslationalIdler::TSDA_CHASSIS));
    d.n("Tensioner|Preload", law[0]);
    d.n("Tensioner|Free Length", l0);
    d.n("Tensioner|Spring Coefficient", law[1]);
    d.n("Tensioner|Damping Coefficient", law[2]);
    d.s("Idler Wheel Input File", wheel);
    return d;
}

// ---- suspensions
// Torque on the arm of the torsional spring and of the optional rotational damper (the template keeps its
// damping in a second functor, which acts on the same joint).
static double spring(ChTranslationalDamperSuspension& s, double angle, double rate) {
    ChLinkRSDA link;
    double t = s.GetSpringTorqueFunctor()->evaluate(0, s.GetSpringRestAngle(), angle, rate, link);
    if (auto d = s.GetDamperTorqueFunctor())
        t += d->evaluate(0, s.GetSpringRestAngle(), angle, rate, link);
    return t;
}
static double shock(ChTranslationalDamperSuspension& s, double length, double rate) {
    ChLinkTSDA link;
    return s.GetShockForceFunctor()->evaluate(0, 0, length, rate, link);
}

static Values suspension_values(ChTranslationalDamperSuspension& s) {
    using S = ChTranslationalDamperSuspension;
    Values v{s.GetArmMass()};
    put3(v, s.GetArmInertia());
    v.insert(v.end(), {s.GetArmVisRadius(), s.GetSpringRestAngle()});
    for (auto p : {S::ARM, S::ARM_CHASSIS, S::ARM_WHEEL, S::SHOCK_C, S::SHOCK_A})
        put3(v, s.GetLocation(p));
    for (double a : {-0.3, 0.0, 0.2})
        for (double rate : {-1.0, 0.0, 2.0})
            v.push_back(spring(s, a, rate));
    for (double rate : {-0.5, 0.0, 0.8})
        v.push_back(shock(s, 0.5, rate));
    return v;
}

static Doc suspension_doc(const std::string& vehicle, const std::string& name, ChTranslationalDamperSuspension& s,
                          const std::string& wheel) {
    using S = ChTranslationalDamperSuspension;
    Doc d;
    modeldoc::header(d, vehicle, name, "TrackSuspension", "TranslationalDamperSuspension");
    d.n("Suspension Arm|Mass", s.GetArmMass());
    d.v3("Suspension Arm|COM", s.GetLocation(S::ARM));
    d.v3("Suspension Arm|Inertia", s.GetArmInertia());
    d.v3("Suspension Arm|Location Chassis", s.GetLocation(S::ARM_CHASSIS));
    d.v3("Suspension Arm|Location Wheel", s.GetLocation(S::ARM_WHEEL));
    d.n("Suspension Arm|Radius", s.GetArmVisRadius());
    const double a0 = s.GetSpringRestAngle();
    const auto torsion = linear([&](double x, double v) { return spring(s, a0 + x, v); }, name + " spring");
    const auto damper = linear([&](double x, double v) { return shock(s, 0.5 + x, v); }, name + " shock");
    if (damper[0] != 0 || damper[1] != 0)
        throw std::runtime_error(name + " shock has a spring");
    d.n("Torsional Spring|Free Angle", a0);
    d.n("Torsional Spring|Spring Constant", torsion[1]);
    d.n("Torsional Spring|Damping Coefficient", torsion[2]);
    d.n("Torsional Spring|Preload", torsion[0]);
    d.v3("Damper|Location Chassis", s.GetLocation(S::SHOCK_C));
    d.v3("Damper|Location Arm", s.GetLocation(S::SHOCK_A));
    d.n("Damper|Damping Coefficient", damper[2]);
    d.s("Road Wheel Input File", wheel);
    return d;
}

// ---- track shoes
static void shapes(Values& v, const utils::ChBodyGeometry& g, const utils::ChBodyGeometry& ground) {
    if (!g.coll_cylinders.empty() || !g.coll_hulls.empty() || !g.coll_meshes.empty() || !g.coll_spheres.empty())
        throw std::runtime_error("only box collision shapes are exported");
    v.push_back(g.materials.size());
    for (const auto& m : g.materials)
        put_mat(v, m);
    v.push_back(g.coll_boxes.size());
    for (const auto& b : g.coll_boxes) {
        bool on = false;
        for (const auto& t : ground.coll_boxes)
            on = on || (t.pos == b.pos && t.dims == b.dims && t.matID == b.matID);
        v.insert(v.end(), {1.0, double(b.matID), double(on)});
        put3(v, b.pos);
        v.insert(v.end(), {b.rot.e0(), b.rot.e1(), b.rot.e2(), b.rot.e3()});
        put3(v, b.dims);
    }
}

static void shapes_doc(Doc& d, const utils::ChBodyGeometry& g, const utils::ChBodyGeometry& ground) {
    for (size_t i = 0; i < g.materials.size(); i++)
        material(d, "Contact|Shoe Materials[" + std::to_string(i) + "]", g.materials[i]);
    for (size_t i = 0; i < g.coll_boxes.size(); i++) {
        const auto& b = g.coll_boxes[i];
        bool on = false;
        for (const auto& t : ground.coll_boxes)
            on = on || (t.pos == b.pos && t.dims == b.dims && t.matID == b.matID);
        const std::string p = "Contact|Shoe Shapes[" + std::to_string(i) + "]|";
        d.s(p + "Type", "BOX");
        d.b(p + "Ground Contact", on);
        d.v3(p + "Location", b.pos);
        d.v(p + "Orientation", {b.rot.e0(), b.rot.e1(), b.rot.e2(), b.rot.e3()});
        d.v3(p + "Dimensions", b.dims);
        d.n(p + "Material Index", b.matID);
    }
}

static Values shoe_values(ChTrackShoe& t) {
    Values v;
    if (auto s = dynamic_cast<ChTrackShoeSinglePin*>(&t)) {
        v.insert(v.end(), {0.0, s->GetHeight(), s->GetShoeMass()});
        put3(v, s->GetShoeInertia());
        put3(v, s->GetLateralContactPoint());
        v.insert(v.end(), {s->GetPitch(), s->GetCylinderRadius(), s->GetFrontCylinderLoc(), s->GetRearCylinderLoc()});
        put_mat(v, s->m_shoe_sprk_minfo);
        shapes(v, s->m_geometry, s->GetGroundContactGeometry());
    } else if (auto s = dynamic_cast<ChTrackShoeDoublePin*>(&t)) {
        v.insert(v.end(), {1.0, s->GetHeight(), s->GetShoeMass()});
        put3(v, s->GetShoeInertia());
        put3(v, s->GetLateralContactPoint());
        v.insert(v.end(), {s->m_topology == DoublePinTrackShoeType::ONE_CONNECTOR ? 0.0 : 1.0, s->GetShoeWidth(),
                           s->GetShoeLength(), s->GetConnectorLength(), s->GetConnectorRadius(), s->GetConnectorWidth(),
                           s->GetConnectorMass()});
        put3(v, s->GetConnectorInertia());
        put_mat(v, s->m_shoe_sprk_minfo);
        shapes(v, s->m_geometry, s->GetGroundContactGeometry());
    } else if (auto s = dynamic_cast<ChTrackShoeBand*>(&t)) {
        // The parameters of BandShoe::to_numbers, up to the guide pin point. An ANCF web has no segments and no bushing.
        auto rigid = dynamic_cast<ChTrackShoeBandBushing*>(&t);
        v.insert(v.end(), {2.0, s->GetBeltWidth(), s->GetHeight(), s->GetTreadMass()});
        put3(v, s->GetTreadInertia());
        v.insert(v.end(), {s->GetTreadLength(), s->GetTreadThickness(), s->GetToothTipLength(), s->GetToothBaseLength(),
                           s->GetToothWidth(), s->GetToothHeight(), s->GetToothArcRadius(), rigid ? double(rigid->GetNumWebSegments()) : 0.0,
                           s->GetWebMass()});
        put3(v, s->GetWebInertia());
        v.insert(v.end(), {s->GetWebLength(), s->GetWebThickness()});
        put3(v, s->GetGuideBoxDimensions());
        v.push_back(s->GetGuideBoxOffsetX());
        if (rigid) {
            const auto b = rigid->GetBushingData();
            v.insert(v.end(), {b->K_lin, b->D_lin, b->K_rot, b->D_rot, b->K_lin_dof, b->D_lin_dof, b->K_rot_dof, b->D_rot_dof});
        } else {
            v.insert(v.end(), 8, 0.0);
        }
        put_mat(v, s->m_pad_matinfo);
        put_mat(v, s->m_body_matinfo);
        put_mat(v, s->m_guide_matinfo);
        put_mat(v, s->m_tooth_matinfo);
        v.push_back(s->GetPitch());
        put3(v, s->GetLateralContactPoint());
        // Element type, elements along and across the web, thickness of the steel layer.
        if (auto a = dynamic_cast<ChTrackShoeBandANCF*>(&t))
            v.insert(v.end(), {a->GetElementType() == ChTrackShoeBandANCF::ElementType::ANCF_4 ? 0.0 : 1.0,
                               double(a->GetNumElementsLength()), double(a->GetNumElementsWidth()),
                               a->GetSteelLayerThickness()});
    }
    return v;
}

static Doc shoe_doc(const std::string& vehicle, const std::string& name, ChTrackShoe& t) {
    Doc d;
    if (auto s = dynamic_cast<ChTrackShoeSinglePin*>(&t)) {
        modeldoc::header(d, vehicle, name, "TrackShoe", "TrackShoeSinglePin");
        d.n("Shoe|Height", s->GetHeight());
        d.n("Shoe|Pitch", s->GetPitch());
        d.n("Shoe|Mass", s->GetShoeMass());
        d.v3("Shoe|Inertia", s->GetShoeInertia());
        d.v3("Guide Pin Center", s->GetLateralContactPoint());
        material(d, "Contact|Cylinder Material", s->m_shoe_sprk_minfo);
        d.n("Contact|Cylinder Shape|Radius", s->GetCylinderRadius());
        d.n("Contact|Cylinder Shape|Front Offset", s->GetFrontCylinderLoc());
        d.n("Contact|Cylinder Shape|Rear Offset", s->GetRearCylinderLoc());
        shapes_doc(d, s->m_geometry, s->GetGroundContactGeometry());
    } else if (auto s = dynamic_cast<ChTrackShoeDoublePin*>(&t)) {
        modeldoc::header(d, vehicle, name, "TrackShoe", "TrackShoeDoublePin");
        const bool one = s->m_topology == DoublePinTrackShoeType::ONE_CONNECTOR;
        d.s("Topology", one ? "One Connector" : "Two Connectors");
        d.n("Shoe|Length", s->GetShoeLength());
        d.n("Shoe|Width", s->GetShoeWidth());
        d.n("Shoe|Height", s->GetHeight());
        d.n("Shoe|Mass", s->GetShoeMass());
        d.v3("Shoe|Inertia", s->GetShoeInertia());
        d.v3("Guide Pin Center", s->GetLateralContactPoint());
        d.n("Connector|Radius", s->GetConnectorRadius());
        d.n("Connector|Length", s->GetConnectorLength());
        d.n("Connector|Width", s->GetConnectorWidth());
        d.n("Connector|Mass", s->GetConnectorMass());
        d.v3("Connector|Inertia", s->GetConnectorInertia());
        material(d, "Contact|Connector Material", s->m_shoe_sprk_minfo);
        shapes_doc(d, s->m_geometry, s->GetGroundContactGeometry());
    } else if (auto s = dynamic_cast<ChTrackShoeBand*>(&t)) {
        auto rigid = dynamic_cast<ChTrackShoeBandBushing*>(&t);
        auto ancf = dynamic_cast<ChTrackShoeBandANCF*>(&t);
        modeldoc::header(d, vehicle, name, "TrackShoe", rigid ? "TrackShoeBandBushing" : "TrackShoeBandANCF");
        d.n("Belt Width", s->GetBeltWidth());
        d.n("Shoe Height", s->GetHeight());
        d.n("Tread|Mass", s->GetTreadMass());
        d.v3("Tread|Inertia", s->GetTreadInertia());
        d.n("Tread|Length", s->GetTreadLength());
        d.n("Tread|Thickness", s->GetTreadThickness());
        d.n("Tread|Tooth Tip Length", s->GetToothTipLength());
        d.n("Tread|Tooth Base Length", s->GetToothBaseLength());
        d.n("Tread|Tooth Width", s->GetToothWidth());
        d.n("Tread|Tooth Height", s->GetToothHeight());
        d.n("Tread|Tooth Arc Radius", s->GetToothArcRadius());
        if (rigid) {
            d.n("Web|Number Segments", rigid->GetNumWebSegments());
        } else {
            d.n("Web|Number Elements Length", ancf->GetNumElementsLength());
            d.n("Web|Number Elements Width", ancf->GetNumElementsWidth());
            d.n("Web|Steel Layer Thickness", ancf->GetSteelLayerThickness());
        }
        d.n("Web|Mass", s->GetWebMass());
        d.v3("Web|Inertia", s->GetWebInertia());
        d.n("Web|Length", s->GetWebLength());
        d.n("Web|Thickness", s->GetWebThickness());
        d.v3("Guide Pin|Dimensions", s->GetGuideBoxDimensions());
        d.n("Guide Pin|Offset", s->GetGuideBoxOffsetX());
        if (rigid)
            bushing(d, "Bushing Data", *rigid->GetBushingData());
        material(d, "Contact Materials|Pad Material", s->m_pad_matinfo);
        material(d, "Contact Materials|Body Material", s->m_body_matinfo);
        material(d, "Contact Materials|Guide Material", s->m_guide_matinfo);
        material(d, "Contact Materials|Tooth Material", s->m_tooth_matinfo);
    } else {
        throw std::runtime_error("unknown shoe type of " + name);
    }
    return d;
}

// ---- brakes and drivelines
static Values brake_values(ChTrackBrake& b) {
    if (auto s = dynamic_cast<ChTrackBrakeShafts*>(&b))
        return {1.0, s->GetMaxBrakingTorque(), s->GetShaftInertia()};
    return {0.0, dynamic_cast<ChTrackBrakeSimple&>(b).GetMaxBrakingTorque(), 0.0};
}

static Doc brake_doc(const std::string& vehicle, const std::string& name, ChTrackBrake& b) {
    Doc d;
    if (auto s = dynamic_cast<ChTrackBrakeShafts*>(&b)) {
        modeldoc::header(d, vehicle, name, "TrackBrake", "TrackBrakeShafts");
        d.n("Maximum Torque", s->GetMaxBrakingTorque());
        d.n("Shaft Inertia", s->GetShaftInertia());
    } else {
        modeldoc::header(d, vehicle, name, "TrackBrake", "TrackBrakeSimple");
        d.n("Maximum Torque", dynamic_cast<ChTrackBrakeSimple&>(b).GetMaxBrakingTorque());
    }
    return d;
}

static Values driveline_values(ChDrivelineTV& l) {
    if (auto s = dynamic_cast<ChSimpleTrackDriveline*>(&l))
        return {0.0, s->GetDifferentialMaxBias()};
    auto& b = dynamic_cast<ChTrackDrivelineBDS&>(l);
    return {1.0, b.GetDriveshaftInertia(), b.GetDifferentialBoxInertia(), b.GetConicalGearRatio(),
            b.GetDifferentialLockingLimit()};
}

static Doc driveline_doc(const std::string& vehicle, const std::string& name, ChDrivelineTV& l) {
    Doc d;
    if (auto s = dynamic_cast<ChSimpleTrackDriveline*>(&l)) {
        modeldoc::header(d, vehicle, name, "TrackDriveline", "SimpleTrackDriveline");
        d.n("Differential Max Bias", s->GetDifferentialMaxBias());
    } else {
        auto& b = dynamic_cast<ChTrackDrivelineBDS&>(l);
        modeldoc::header(d, vehicle, name, "TrackDriveline", "TrackDrivelineBDS");
        d.n("Driveshaft Inertia", b.GetDriveshaftInertia());
        d.n("Differential Box Inertia", b.GetDifferentialBoxInertia());
        d.n("Conical Gear Ratio", b.GetConicalGearRatio());
        d.n("Differential Locking Limit", b.GetDifferentialLockingLimit());
    }
    return d;
}

// ---- chassis
static Values chassis_values(ChChassis& c) {
    const ChMatrix33<> j = c.GetBodyInertia();
    const ChCoordsys<> driver = c.GetLocalDriverCoordsys();
    Values v{c.GetBodyMass()};
    put3(v, c.GetBodyCOMFrame().GetPos());
    for (int r = 0; r < 3; r++)
        for (int k = 0; k < 3; k++)
            v.push_back(j(r, k));
    put3(v, driver.pos);
    v.insert(v.end(), {driver.rot.e0(), driver.rot.e1(), driver.rot.e2(), driver.rot.e3()});
    return v;
}

static Doc chassis_doc(const std::string& vehicle, const std::string& name, ChChassis& c) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Chassis", "RigidChassis");
    const ChMatrix33<> j = c.GetBodyInertia();
    const ChCoordsys<> driver = c.GetLocalDriverCoordsys();
    d.v3("Components[]|Centroidal Frame|Location", c.GetBodyCOMFrame().GetPos());
    d.v("Components[]|Centroidal Frame|Orientation", {1, 0, 0, 0});
    d.n("Components[]|Mass", c.GetBodyMass());
    d.v("Components[]|Moments of Inertia", {j(0, 0), j(1, 1), j(2, 2)});
    d.v("Components[]|Products of Inertia", {j(0, 1), j(0, 2), j(1, 2)});
    d.b("Components[]|Void", false);
    d.v3("Driver Position|Location", driver.pos);
    d.v("Driver Position|Orientation", {driver.rot.e0(), driver.rot.e1(), driver.rot.e2(), driver.rot.e3()});
    return d;
}

// ---- track assemblies
static ChContactMaterialData web_material(ChTrackAssemblyBandANCF& a) {
    a.CreateContactMaterial(ChContactMethod::SMC);
    return smc_data(a.m_contact_material);
}

static Values layer_values(ChTrackAssemblyBandANCF& a) {
    Values v{a.m_rubber_rho};
    put3(v, a.m_rubber_E);
    put3(v, a.m_rubber_nu);
    put3(v, a.m_rubber_G);
    v.push_back(a.m_steel_rho);
    put3(v, a.m_steel_E);
    put3(v, a.m_steel_nu);
    put3(v, a.m_steel_G);
    const auto m = web_material(a);
    v.insert(v.end(), {a.m_angle_1, a.m_angle_2, a.m_angle_3, a.m_alpha, m.mu, m.cr, m.kn, m.gn,
                       a.m_contact_type == ChTrackAssemblyBandANCF::ContactSurfaceType::TRIANGLE_MESH ? 1.0 : 0.0});
    return v;
}

static Values assembly_values(ChTrackAssembly& a) {
    Values v;
    double kind = dynamic_cast<ChTrackAssemblySinglePin*>(&a) ? 0 : dynamic_cast<ChTrackAssemblyDoublePin*>(&a) ? 1 :
                  dynamic_cast<ChTrackAssemblyBandANCF*>(&a) ? 3 : 2;
    v.insert(v.end(), {kind, double(a.GetNumTrackShoes()), double(a.GetTrackSuspensions().size()), double(a.GetNumRollers())});
    put3(v, a.GetSprocketLocation());
    put3(v, a.GetIdlerLocation());
    if (auto s = dynamic_cast<ChTrackAssemblySegmented*>(&a)) {
        if (auto f = s->GetTorqueFunctor()) {
            ChLinkRSDA link;
            v.insert(v.end(), {1.0, f->evaluate(0, 0, -1, 0, link), f->evaluate(0, 0, 0, -1, link)});
        } else {
            v.insert(v.end(), {0.0, 0.0, 0.0});
        }
        if (auto b = s->GetBushingData())
            v.insert(v.end(), {1.0, b->K_lin, b->D_lin, b->K_rot, b->D_rot, b->K_lin_dof, b->D_lin_dof, b->K_rot_dof,
                               b->D_rot_dof});
        else
            v.insert(v.end(), 9, 0.0);
    } else {
        v.insert(v.end(), 12, 0.0);
    }
    for (size_t i = 0; i < a.GetTrackSuspensions().size(); i++)
        put3(v, a.GetRoadWhelAssemblyLocation(int(i)));
    for (size_t i = 0; i < a.GetNumRollers(); i++)
        put3(v, a.GetRollerLocation(int(i)));
    v.insert(v.end(), {double(a.GetSprocket()->GetNumTeeth()), a.GetSprocket()->GetAssemblyRadius(),
                       a.GetIdler()->GetWheelRadius()});
    for (size_t i = 0; i < a.GetTrackSuspensions().size(); i++)
        v.push_back(a.GetTrackSuspension(i)->GetWheelRadius());
    for (size_t i = 0; i < a.GetNumRollers(); i++)
        v.push_back(a.GetRoller(i)->GetRadius());
    return v;
}

// Names of the part descriptions of an assembly.
struct AssemblyParts {
    std::string sprocket, brake, idler, shoe;
    std::vector<std::string> suspensions, rollers;
};

static Doc assembly_doc(const std::string& vehicle, const std::string& name, ChTrackAssembly& a, const AssemblyParts& p) {
    Doc d;
    const bool single = dynamic_cast<ChTrackAssemblySinglePin*>(&a), dbl = dynamic_cast<ChTrackAssemblyDoublePin*>(&a);
    modeldoc::header(d, vehicle, name, "TrackAssembly",
                     single ? "TrackAssemblySinglePin" : dbl ? "TrackAssemblyDoublePin" :
                     dynamic_cast<ChTrackAssemblyBandANCF*>(&a) ? "TrackAssemblyBandANCF" : "TrackAssemblyBandBushing");
    d.s("Sprocket|Input File", p.sprocket);
    d.v3("Sprocket|Location", a.GetSprocketLocation());
    d.s("Brake|Input File", p.brake);
    d.s("Idler|Input File", p.idler);
    d.v3("Idler|Location", a.GetIdlerLocation());
    for (size_t i = 0; i < a.GetTrackSuspensions().size(); i++) {
        const std::string k = "Suspension Subsystems[" + std::to_string(i) + "]|";
        d.s(k + "Input File", p.suspensions.at(i));
        d.b(k + "Has Shock", a.GetTrackSuspension(i)->m_has_shock);
        d.v3(k + "Location", a.GetRoadWhelAssemblyLocation(int(i)));
    }
    for (size_t i = 0; i < a.GetNumRollers(); i++) {
        const std::string k = "Rollers[" + std::to_string(i) + "]|";
        d.s(k + "Input File", p.rollers.at(i));
        d.v3(k + "Location", a.GetRollerLocation(int(i)));
    }
    d.s("Track Shoes|Input File", p.shoe);
    d.n("Track Shoes|Number Shoes", a.GetNumTrackShoes());
    if (auto s = dynamic_cast<ChTrackAssemblySegmented*>(&a)) {
        if (auto f = s->GetTorqueFunctor()) {
            ChLinkRSDA link;
            const auto law = linear([&](double x, double v) { return f->evaluate(0, 0, x, v, link); }, name + " RSDA");
            if (law[0] != 0)
                throw std::runtime_error(name + " RSDA has a preload");
            d.n("Track Shoes|RSDA Data|Stiffness Rotational", law[1]);
            d.n("Track Shoes|RSDA Data|Damping Rotational", law[2]);
        }
        if (auto b = s->GetBushingData())
            bushing(d, "Track Shoes|Bushing Data", *b);
    }
    if (auto s = dynamic_cast<ChTrackAssemblyBandANCF*>(&a)) {
        auto layer = [&](const std::string& p, double rho, const ChVector3d& E, const ChVector3d& nu, const ChVector3d& G) {
            d.n(p + "|Density", rho);
            d.v3(p + "|E", E);
            d.v3(p + "|nu", nu);
            d.v3(p + "|G", G);
        };
        layer("Layer Materials|Steel", s->m_steel_rho, s->m_steel_E, s->m_steel_nu, s->m_steel_G);
        layer("Layer Materials|Rubber", s->m_rubber_rho, s->m_rubber_E, s->m_rubber_nu, s->m_rubber_G);
        d.v3("Layer Materials|Ply Angles", ChVector3d(s->m_angle_1, s->m_angle_2, s->m_angle_3));
        d.n("Layer Materials|Structural Damping Coefficient", s->m_alpha);
        material(d, "Mesh Contact Material", web_material(*s));
    }
    return d;
}

static double difference(const Values& a, const Values& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

static std::string dir;
static std::ofstream table, csv, trip, shoes, bodies;
static int vehicle_index = 0;
static std::map<std::string, std::string> written;  // description name -> JSON file
static int row = 0;
static std::map<std::string, Values> first;  // description name -> numbers of the class described

// A part that several objects share by name (five suspensions per side, an idler of several assemblies) is described
// once; every later object of that name must give the same numbers.
static bool repeat(const std::string& n, const Values& v) {
    if (!first.count(n))
        return false;
    if (first.at(n) != v)
        throw std::runtime_error("objects of one description differ: " + n);
    return true;
}

// Write the JSON file of a description for the C++ file constructors: an "Input File" that names a description
// becomes the path of its file, which is written before.
static std::string file_of(const Doc& d) {
    if (written.count(d.name))
        throw std::runtime_error("description written twice: " + d.name);
    Doc f = d;
    for (auto& r : f.rows)
        if (r.kind == 's' && r.path.back().size() >= 10 && r.path.back().compare(r.path.back().size() - 10, 10, "Input File") == 0)
            r.s = written.at(r.s);
    const std::string file = dir + "/" + d.name + ".json";
    std::ofstream(file) << f.json();
    written[d.name] = file;
    return file;
}

static void record(int group, const Doc& d, const Values& cls, const Values& json) {
    first[d.name] = cls;
    d.tsv(table);
    csv << row << ',' << group;
    for (double x : cls)
        csv << ',' << x;
    csv << '\n';
    trip << row++ << ',' << d.vehicle << ',' << d.name << ',' << difference(cls, json) << '\n';
}

// Describe a part once; parts shared by several assemblies keep their first description.
static void sprocket(const std::string& v, const std::string& n, ChSprocket& s, int kind) {
    if (repeat(n, sprocket_values(s, kind, sprocket_material(s))))
        return;
    Doc d = sprocket_doc(v, n, s, kind);
    const ChContactMaterialData m = sprocket_material(s);
    std::unique_ptr<ChSprocket> j;
    const std::string file = file_of(d);
    if (kind == 0)
        j.reset(new SprocketSinglePin(file));
    else if (kind == 1)
        j.reset(new SprocketDoublePin(file));
    else
        j.reset(new SprocketBand(file));
    // ChSprocket::~ChSprocket dereferences the null gear body of a sprocket that was never initialised.
    ChSprocket* leak = j.release();
    record(1, d, sprocket_values(s, kind, m), sprocket_values(*leak, kind, sprocket_material(*leak)));
}

static void wheel(const std::string& v, const std::string& n, ChDoubleTrackWheel& w) {
    if (repeat(n, wheel_values(w)))
        return;
    Doc d = wheel_doc(v, n, w);
    const std::string file = file_of(d);
    DoubleTrackWheel& j = *new DoubleTrackWheel(file);
    record(4, d, wheel_values(w), wheel_values(j));
}

static void idler(const std::string& v, const std::string& n, ChTranslationalIdler& i, const std::string& w) {
    if (repeat(n, idler_values(i)))
        return;
    wheel(v, w, dynamic_cast<ChDoubleTrackWheel&>(*i.GetIdlerWheel()));
    Doc d = idler_doc(v, n, i, w);
    const std::string file = file_of(d);
    TranslationalIdler& j = *new TranslationalIdler(file);
    record(5, d, idler_values(i), idler_values(j));
}

static void suspension(const std::string& v, const std::string& n, ChTranslationalDamperSuspension& s, const std::string& w) {
    if (repeat(n, suspension_values(s)))
        return;
    wheel(v, w, dynamic_cast<ChDoubleTrackWheel&>(*s.GetRoadWheel()));
    Doc d = suspension_doc(v, n, s, w);
    const std::string file = file_of(d);
    TranslationalDamperSuspension& j = *new TranslationalDamperSuspension(file, s.m_has_shock, false);
    record(6, d, suspension_values(s), suspension_values(j));
}

static void shoe(const std::string& v, const std::string& n, ChTrackShoe& t) {
    if (repeat(n, shoe_values(t)))
        return;
    Doc d = shoe_doc(v, n, t);
    const std::string file = file_of(d);
    ChTrackShoe* j;
    if (dynamic_cast<ChTrackShoeSinglePin*>(&t))
        j = new TrackShoeSinglePin(file);
    else if (dynamic_cast<ChTrackShoeDoublePin*>(&t))
        j = new TrackShoeDoublePin(file);
    else if (dynamic_cast<ChTrackShoeBandANCF*>(&t))
        j = new TrackShoeBandANCF(file);
    else
        j = new TrackShoeBandBushing(file);
    record(0, d, shoe_values(t), shoe_values(*j));
}

static void brake(const std::string& v, const std::string& n, ChTrackBrake& b) {
    if (repeat(n, brake_values(b)))
        return;
    Doc d = brake_doc(v, n, b);
    const std::string file = file_of(d);
    ChTrackBrake* j;
    if (dynamic_cast<ChTrackBrakeShafts*>(&b))
        j = new TrackBrakeShafts(file);
    else
        j = new TrackBrakeSimple(file);
    record(3, d, brake_values(b), brake_values(*j));
}

static void driveline(const std::string& v, const std::string& n, ChDrivelineTV& l) {
    if (repeat(n, driveline_values(l)))
        return;
    Doc d = driveline_doc(v, n, l);
    const std::string file = file_of(d);
    ChDrivelineTV* j;
    if (dynamic_cast<ChSimpleTrackDriveline*>(&l))
        j = new SimpleTrackDriveline(file);
    else
        j = new TrackDrivelineBDS(file);
    record(7, d, driveline_values(l), driveline_values(*j));
}

static void chassis(const std::string& v, const std::string& n, ChChassis& c) {
    if (repeat(n, chassis_values(c)))
        return;
    Doc d = chassis_doc(v, n, c);
    const std::string file = file_of(d);
    RigidChassis j(file);
    record(8, d, chassis_values(c), chassis_values(j));
}

// Name of a part description: the class name of the part, with the side for parts that the C++ classes build per
// side from one class (idlers and suspensions), as the classes name the left and right objects.
static std::string side_name(const std::string& base, int side) { return base + (side == 0 ? "_Left" : "_Right"); }

static std::string assembly(const std::string& v, const std::string& n, ChTrackAssembly& a, int side,
                            const std::string& prefix, const std::string& shoe_name) {
    AssemblyParts p;
    const std::string s = side == 0 ? "Left" : "Right";
    auto sp = a.GetSprocket();
    const int kind = std::dynamic_pointer_cast<ChSprocketSinglePin>(sp) ? 0 : std::dynamic_pointer_cast<ChSprocketDoublePin>(sp) ? 1 : 2;
    const char* sk[] = {"SprocketSinglePin", "SprocketDoublePin", "SprocketBand"};
    p.sprocket = prefix + "_" + sk[kind] + s;
    sprocket(v, p.sprocket, *sp, kind);
    auto br = a.GetBrake();
    // The class brake is described; the assembly names the brake of BrakeType::SIMPLE, the type that every
    // assembly of this generator receives and that the classes ignore (M113 builds the simple brake, Marder the
    // shafts brake; vehicle_models::tracked_json gives the built brake with compiled_quirks).
    brake(v, prefix + (std::dynamic_pointer_cast<ChTrackBrakeShafts>(br) ? "_BrakeShafts" : "_BrakeSimple"), *br);
    p.brake = prefix + "_BrakeSimple";
    p.idler = side_name(prefix + "_Idler", side);
    idler(v, p.idler, dynamic_cast<ChTranslationalIdler&>(*a.GetIdler()), prefix + "_IdlerWheel" + s);
    for (size_t i = 0; i < a.GetTrackSuspensions().size(); i++) {
        p.suspensions.push_back(side_name(prefix + "_Suspension", side));
        suspension(v, p.suspensions.back(), dynamic_cast<ChTranslationalDamperSuspension&>(*a.GetTrackSuspension(i)),
                   prefix + "_RoadWheel" + s);
    }
    for (size_t i = 0; i < a.GetNumRollers(); i++) {
        p.rollers.push_back(prefix + "_SupportRoller" + s);
        wheel(v, p.rollers.back(), dynamic_cast<ChDoubleTrackWheel&>(*a.GetRoller(i)));
    }
    p.shoe = shoe_name;
    shoe(v, p.shoe, *a.GetTrackShoe(0));
    Doc d = assembly_doc(v, n, a, p);
    const std::string file = file_of(d);
    ChTrackAssembly* j;
    if (dynamic_cast<ChTrackAssemblySinglePin*>(&a))
        j = new TrackAssemblySinglePin(file);
    else if (dynamic_cast<ChTrackAssemblyDoublePin*>(&a))
        j = new TrackAssemblyDoublePin(file);
    else if (dynamic_cast<ChTrackAssemblyBandANCF*>(&a))
        j = new TrackAssemblyBandANCF(file);
    else
        j = new TrackAssemblyBandBushing(file);
    record(2, d, assembly_values(a), assembly_values(*j));
    if (auto b = dynamic_cast<ChTrackAssemblyBandANCF*>(&a)) {
        csv << row - 1 << ",10";
        for (double x : layer_values(*b))
            csv << ',' << x;
        csv << '\n';
    }
    return n;
}

// The vehicle row: offsets, chassis mass and the placed sprockets and idlers of a vehicle initialized at the origin.
static Values vehicle_values(ChTrackedVehicle& t) {
    // The contact surface of the ANCF belt needs a collision system.
    if (std::dynamic_pointer_cast<ChTrackAssemblyBandANCF>(t.GetTrackAssembly(LEFT)))
        t.GetSystem()->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    t.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT));
    Values v{t.GetTrackAssembly(LEFT)->m_rel_loc.y(), t.GetTrackAssembly(RIGHT)->m_rel_loc.y(), t.GetChassis()->GetBodyMass()};
    for (auto side : {LEFT, RIGHT}) {
        auto a = t.GetTrackAssembly(side);
        v.push_back(a->GetNumTrackShoes());
        put3(v, a->GetSprocket()->GetGearBody()->GetPos());
        put3(v, a->GetIdler()->GetWheelBody()->GetPos());
    }
    return v;
}

static void describe_vehicle(const std::string& v, const std::string& n, ChTrackedVehicle& t, const std::string& prefix,
                    const std::string& assembly_base, const std::string& shoe_name) {
    std::string tracks[2];
    for (int side = 0; side < 2; side++) {
        const std::string an = assembly_base + (side == 0 ? "Left" : "Right");
        if (!written.count(an))
            assembly(v, an, *t.GetTrackAssembly(VehicleSide(side)), side, prefix, shoe_name);
        tracks[side] = an;
    }
    const std::string cn = prefix + "_Chassis";
    chassis(v, cn, *t.GetChassis());
    auto dl = t.GetDriveline();
    const std::string dn = prefix + (std::dynamic_pointer_cast<ChSimpleTrackDriveline>(dl) ? "_SimpleDriveline" : "_DrivelineBDS");
    driveline(v, dn, *dl);
    const Values cls = vehicle_values(t);
    if (n == "M113_Vehicle_SinglePin")
        for (auto side : {LEFT, RIGHT})
            for (size_t i = 0; i < t.GetTrackAssembly(side)->GetNumTrackShoes(); i++) {
                auto body = t.GetTrackAssembly(side)->GetTrackShoe(i)->GetShoeBody();
                const ChVector3d p = body->GetPos();
                const ChQuaternion<> q = body->GetRot();
                shoes << side << ',' << i << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ','
                      << q.e1() << ',' << q.e2() << ',' << q.e3() << '\n';
            }
    // Every body after Initialize at the origin.
    auto put = [&](int side, int kind, size_t index, const ChBody& b) {
        const ChFrame<> com = b.GetFrameCOMToAbs(), ref = b.GetFrameRefToAbs();
        const ChVector3d c = com.GetPos(), p = ref.GetPos();
        const ChQuaternion<> q = ref.GetRot();
        bodies << vehicle_index << ',' << side << ',' << kind << ',' << index << ',' << b.GetMass() << ',' << c.x()
               << ',' << c.y() << ',' << c.z() << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0()
               << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << '\n';
    };
    put(-1, 0, 0, *t.GetChassisBody());
    for (auto side : {LEFT, RIGHT}) {
        auto a = t.GetTrackAssembly(side);
        put(side, 1, 0, *a->GetSprocket()->GetGearBody());
        put(side, 2, 0, *a->GetIdler()->GetCarrierBody());
        put(side, 3, 0, *a->GetIdler()->GetWheelBody());
        for (size_t i = 0; i < a->GetTrackSuspensions().size(); i++) {
            put(side, 4, i, *a->GetTrackSuspension(i)->GetCarrierBody());
            put(side, 5, i, *a->GetTrackSuspension(i)->GetWheelBody());
        }
        for (size_t i = 0; i < a->GetNumRollers(); i++)
            put(side, 6, i, *a->GetRoller(i)->GetBody());
        for (size_t i = 0; i < a->GetNumTrackShoes(); i++) {
            auto s = a->GetTrackShoe(i);
            put(side, 7, i, *s->GetShoeBody());
            if (auto dp = std::dynamic_pointer_cast<ChTrackShoeDoublePin>(s)) {
                put(side, 8, i, *dp->m_connector_L);
                if (dp->m_connector_R)
                    put(side, 9, i, *dp->m_connector_R);
            } else if (auto bb = std::dynamic_pointer_cast<ChTrackShoeBandBushing>(s)) {
                for (size_t k = 0; k < bb->m_web_segments.size(); k++)
                    put(side, 10, i * 1000 + k, *bb->m_web_segments[k]);
            }
        }
    }
    vehicle_index++;
    Doc d;
    modeldoc::header(d, v, n, "Vehicle", "TrackedVehicle");
    d.s("Chassis|Input File", cn);
    for (int side = 0; side < 2; side++) {
        const std::string k = "Track Assemblies[" + std::to_string(side) + "]|";
        d.s(k + "Input File", tracks[side]);
        d.n(k + "Offset", cls[side]);
    }
    d.s("Driveline|Input File", dn);
    const std::string file = file_of(d);
    TrackedVehicle& j = *new TrackedVehicle(file, ChContactMethod::NSC);
    record(9, d, cls, vehicle_values(j));
}

int main(int, char** argv) {
    dir = argv[1];
    SetChronoDataPath(std::string(argv[2]) + "/");
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    // GetVehicleDataFile prefixes the vehicle data path to the paths that the descriptions hold.
    SetVehicleDataPath("");
    table.open(dir + "/tracked.tsv");
    csv.open(dir + "/tracked.csv");
    trip.open(dir + "/roundtrip.csv");
    shoes.open(dir + "/shoes.csv");
    shoes << std::setprecision(17);
    bodies.open(dir + "/bodies.csv");
    bodies << std::setprecision(17);
    csv << std::setprecision(17);
    trip << std::setprecision(17);
    using namespace chrono::vehicle::m113;
    using namespace chrono::vehicle::marder;
    // The M113 vehicles with the default options of M113 (simple brakes, no bushings, no RSDA; the double-pin vehicle
    // with the BDS driveline, the others with the simple driveline), the
    // single-pin and double-pin chains with track bushings and RSDA, the BDS driveline, and the brakes that the
    // assemblies do not build: every M113 assembly builds M113_BrakeSimple and every Marder assembly
    // Marder_BrakeShafts, whatever their brake_type argument.
    {
        M113_Vehicle_SinglePin m(false, DrivelineTypeTV::SIMPLE, BrakeType::SIMPLE, false, false, false, ChContactMethod::NSC);
        describe_vehicle("m113", "M113_Vehicle_SinglePin", m, "M113", "M113_TrackAssemblySinglePin", "M113_TrackShoeSinglePin");
    }
    {
        M113_Vehicle_DoublePin m(false, DoublePinTrackShoeType::ONE_CONNECTOR, DrivelineTypeTV::BDS, BrakeType::SIMPLE, false,
                                 false, false, ChContactMethod::NSC);
        describe_vehicle("m113", "M113_Vehicle_DoublePin", m, "M113", "M113_TrackAssemblyDoublePin", "M113_TrackShoeDoublePin");
    }
    {
        M113_Vehicle_BandBushing m(false, DrivelineTypeTV::SIMPLE, BrakeType::SIMPLE, false, ChContactMethod::NSC);
        describe_vehicle("m113", "M113_Vehicle_BandBushing", m, "M113", "M113_TrackAssemblyBandBushing", "M113_TrackShoeBandBushing");
    }
    for (int side = 0; side < 2; side++) {
        // ChSprocket::~ChSprocket dereferences the gear body of a sprocket that was never initialised: the
        // assemblies that no vehicle initializes are leaked.
        auto& a = *new M113_TrackAssemblySinglePin(VehicleSide(side), BrakeType::SIMPLE, true, false, true);
        assembly("m113", std::string("M113_TrackAssemblySinglePinBushingsRSDA") + (side ? "Right" : "Left"), a, side, "M113",
                 "M113_TrackShoeSinglePin");
        auto& b = *new M113_TrackAssemblyDoublePin(VehicleSide(side), DoublePinTrackShoeType::TWO_CONNECTORS,
                                                   BrakeType::SIMPLE, true, false, true);
        assembly("m113", std::string("M113_TrackAssemblyDoublePinTwoConnectorsBushingsRSDA") + (side ? "Right" : "Left"),
                 b, side, "M113", "M113_TrackShoeDoublePinTwoConnectors");
    }
    // The brake_type argument: each assembly class builds the same brake for BrakeType::SHAFTS as for SIMPLE.
    for (int side = 0; side < 2; side++) {
        const VehicleSide v = VehicleSide(side);
        ChTrackAssembly* shafts[] = {new M113_TrackAssemblySinglePin(v, BrakeType::SHAFTS, false, false, false),
                                     new M113_TrackAssemblyDoublePin(v, DoublePinTrackShoeType::ONE_CONNECTOR,
                                                                     BrakeType::SHAFTS, false, false, false),
                                     new M113_TrackAssemblyBandBushing(v, BrakeType::SHAFTS, false)};
        for (auto a : shafts)
            if (!std::dynamic_pointer_cast<M113_BrakeSimple>(a->GetBrake()))
                throw std::runtime_error("an M113 assembly honours BrakeType::SHAFTS");
        auto marder = new Marder_TrackAssemblySinglePin(v, BrakeType::SIMPLE);
        if (!std::dynamic_pointer_cast<Marder_BrakeShafts>(marder->GetBrake()))
            throw std::runtime_error("a Marder assembly honours BrakeType::SIMPLE");
    }
    {
        auto& b = *new M113_BrakeShafts("brake");
        brake("m113", "M113_BrakeShafts", b);
    }
    {
        auto& b = *new Marder_BrakeSimple("brake");
        brake("marder", "Marder_BrakeSimple", b);
        Marder_Vehicle m(false, TrackShoeType::SINGLE_PIN, DrivelineTypeTV::SIMPLE, BrakeType::SIMPLE, ChContactMethod::NSC);
        describe_vehicle("marder", "Marder_Vehicle", m, "Marder", "Marder_TrackAssemblySinglePin", "Marder_TrackShoeSinglePin");
    }
    // The assemblies of M113_Vehicle_BandANCF with the default shells of its constructor. Group 10 has the
    // layers of the class. The C++ reader loses the steel of a file (TrackAssemblyBandANCF.cpp:214), which does not show
    // here: M113 uses the default steel.
    for (int side = 0; side < 2; side++) {
        auto& a = *new M113_TrackAssemblyBandANCF(VehicleSide(side), BrakeType::SIMPLE, ChTrackShoeBandANCF::ElementType::ANCF_4,
                                                  false, 3, 4, false);
        assembly("m113", std::string("M113_TrackAssemblyBandANCF") + (side ? "Right" : "Left"), a, side, "M113",
                 "M113_TrackShoeBandANCF");
    }
    {
        // Kept: the destructor of ChTrackShoeBandANCF reads its first link, which a shoe without Connect lacks.
        auto& m = *new M113_Vehicle_BandANCF(false, ChTrackShoeBandANCF::ElementType::ANCF_4, false, 3, 4, DrivelineTypeTV::SIMPLE,
                                             BrakeType::SIMPLE, false, ChContactMethod::NSC);
        describe_vehicle("m113", "M113_Vehicle_BandANCF", m, "M113", "M113_TrackAssemblyBandANCF", "M113_TrackShoeBandANCF");
    }
    if (!table || !csv || !trip || !shoes || !bodies)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for f in "$models"/m113/*.cpp "$models"/m113/*/*.cpp "$models"/marder/*.cpp "$models"/marder/*/*.cpp; do
    case "$f" in */M113.cpp | */Marder.cpp) ;; *) sources+=("$f") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
mkdir -p "$tmp/files"
"$tmp/reference" "$tmp/files" "$root/data" > "$tmp/log.txt"
mv "$tmp/files/tracked.tsv" "$tmp/files/tracked.csv" "$tmp/files/roundtrip.csv" "$tmp/files/shoes.csv" "$tmp/files/bodies.csv" "$out/"
