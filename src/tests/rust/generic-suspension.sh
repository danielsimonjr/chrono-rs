#!/usr/bin/env bash
# Usage: bash generic-suspension.sh BUILD OUT
# Real GenericWheeledSuspension subsystems read with ReadSuspensionJSON and mounted at (1.3, 0, 0.05) m on the fixed, tilted
# chassis of suspension-queries.sh with a real steering (HMMWV_PitmanArm.json, or UAZBUS_RotaryArm.json for case 1) at
# (1.5, 0.1, 0.1) m. Cases, in the order of rust/tests/generic_suspension.rs: 0 the HMMWV replica, 1 the UAZBUS replica, 2
# rust/tests/generic-suspension.json, whose spring hangs from a Balancer on compliant pins at (1.3, 0, 0.4) m and which has
# bushings, an unmirrored body, named sides, products of inertia, camber and toe. The wheels start at 4 and -6 rad/s; four
# phases of 40 steps of 1 ms follow with a vertical force at each spindle center (0, 2000, -1000 and 3500 N).
# Output: OUT/generic-suspension.csv. Rows start with the case index and a kind; elements have a name and a side (0 left, 1
# right, -1 unmirrored) and come sorted by them:
#  0 GetTemplateName, IsSteerable, IsIndependent, GetMass, GetTrack, getSpindleMass, getSpindlePos xyz, getSpindleRadius,
#    getSpindleWidth, getSpindleInertia xyz, getAxleInertia, getCamberAngle, getToeAngle
#  1 body (the spindles as "spindle") at assembly: name, side, mass, center xyz, inertia in world axes (xx yy zz xy xz yz)
#  2 inertia properties at a step (0 or 160): step, GetCOMFrame position xyz, GetInertia row by row
#  3 ReportSuspensionForce: step, name, side, force, length, velocity (step 0 and the end of each phase; unmirrored elements
#    from the element itself)
#  4 ReportSuspensionTorque: step, name, side, torque, angle, velocity
#  5 spindle: step, side, position xyz, quaternion wxyz, velocity xyz, angular velocity xyz (world)
#  6 GetAntirollBody: side, center xyz of the body
#  7 cylinder of AddVisualizationAssets(PRIMITIVES) (8 sphere, 9 box): body center xyz, then in world axes both end points
#    xyz and the radius (center xyz and radius; center xyz, quaternion wxyz and full dimensions xyz)
#  10 spring or segment along a link (0 spring, 1 segment): both end points xyz in the world, then radius, resolution, turns
#  11 number of shapes left by RemoveVisualizationAssets
#  12 LogConstraintViolations(side) with every free body displaced as in suspension-queries.sh: side, name, type, components
#  13 PopulateComponentList: numbers of bodies, shafts, joints, bushings, spring-dampers and rotational springs
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_vehicle shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
data="$root/data/vehicle"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/generic-suspension.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
old='"Pin Direction":  [0, 1, 0]'
new='"Pin Direction": [1, 4, 0.5], "Bushing Data": { "Stiffness Linear": 7e6, "Stiffness Rotational": 1e5, "Damping Linear": 3e3, "Damping Rotational": 1e2, "DOF": { "Stiffness Linear": 0, "Stiffness Rotational": 500, "Damping Linear": 0, "Damping Rotational": 20 } }'
text=$(<"$data/mtv/chassis/MTV_Balancer.json")
[[ $text == *"$old"* ]] || { echo "MTV_Balancer.json: nothing to replace" >&2; exit 1; }
printf '%s\n' "${text//"$old"/"$new"}" > "$tmp/balancer.json"
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
// The parts of the suspension are private.
#define protected public
#define private public
#include "chrono_vehicle/wheeled_vehicle/suspension/ChGenericWheeledSuspension.h"
#undef private
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#undef protected

using namespace chrono;
using namespace chrono::vehicle;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};


static std::ofstream csv;
static void put(const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void put(const ChQuaternion<>& q) { csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

using Suspension = ChGenericWheeledSuspension;

// The keys of a map in the order of name and side.
template <class M>
static std::vector<typename M::key_type> keys(const M& map) {
    std::vector<typename M::key_type> k;
    for (auto& item : map)
        k.push_back(item.first);
    std::sort(k.begin(), k.end(), [](auto& a, auto& b) { return std::tie(a.name, a.side) < std::tie(b.name, b.side); });
    return k;
}

static void body(int id, const std::string& name, int side, ChBody& b) {
    csv << id << ",1," << name << ',' << side << ',' << b.GetMass();
    put(b.GetPos());
    const ChMatrix33<> R(b.GetRot());
    const ChMatrix33<> I = R * b.GetInertia() * R.transpose();
    csv << ',' << I(0, 0) << ',' << I(1, 1) << ',' << I(2, 2) << ',' << I(0, 1) << ',' << I(0, 2) << ',' << I(1, 2) << '\n';
}

static void report(int id, int step, ChChassis& chassis, Suspension& s) {
    if (step == 0 || step == 160) {
        chassis.UpdateInertiaProperties();
        s.UpdateInertiaProperties();
        csv << id << ",2," << step;
        put(s.GetCOMFrame().GetPos());
        for (int i = 0; i < 9; i++)
            csv << ',' << s.GetInertia()(i / 3, i % 3);
        csv << '\n';
    }
    for (int side = 0; side < 2; side++) {
        const auto vs = static_cast<VehicleSide>(side);
        std::map<std::string, ChSuspension::ForceTSDA*> forces;
        auto list = s.ReportSuspensionForce(vs);
        for (auto& f : list)
            forces[f.name] = &f;
        for (auto& f : forces)
            csv << id << ",3," << step << ',' << f.first << ',' << side << ',' << f.second->force << ',' << f.second->length << ','
                << f.second->velocity << '\n';
        std::map<std::string, ChSuspension::ForceRSDA*> torques;
        auto turns = s.ReportSuspensionTorque(vs);
        for (auto& t : turns)
            torques[t.name] = &t;
        for (auto& t : torques)
            csv << id << ",4," << step << ',' << t.first << ',' << side << ',' << t.second->torque << ',' << t.second->angle << ','
                << t.second->velocity << '\n';
        auto spindle = s.GetSpindle(vs);
        csv << id << ",5," << step << ',' << side;
        put(spindle->GetPos());
        put(spindle->GetRot());
        put(spindle->GetPosDt());
        put(spindle->GetAngVelParent());
        csv << '\n';
    }
    for (auto& k : keys(s.m_susp_tsdas))
        if (k.side == -1) {
            auto t = s.m_susp_tsdas[k].tsda;
            csv << id << ",3," << step << ',' << k.name << ",-1," << t->GetForce() << ',' << t->GetLength() << ',' << t->GetVelocity()
                << '\n';
        }
    for (auto& k : keys(s.m_susp_rsdas))
        if (k.side == -1) {
            auto t = s.m_susp_rsdas[k].rsda;
            csv << id << ",4," << step << ',' << k.name << ",-1," << t->GetTorque() << ',' << t->GetAngle() << ',' << t->GetVelocity()
                << '\n';
        }
}

static void shapes(int id, const std::vector<std::shared_ptr<ChBody>>& bodies, ChSystem& sys, Suspension& s) {
    for (auto& b : bodies)
        for (const auto& i : b->GetVisualModel()->GetShapeInstances()) {
            const auto frame = b->GetFrameRefToAbs() * i.frame;
            if (auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(i.shape)) {
                csv << id << ",7";
                put(b->GetPos());
                for (double end : {-0.5, 0.5})
                    put(frame.TransformPointLocalToParent(ChVector3d(0, 0, end * c->GetHeight())));
                csv << ',' << c->GetRadius() << '\n';
            } else if (auto c = std::dynamic_pointer_cast<ChVisualShapeSphere>(i.shape)) {
                csv << id << ",8";
                put(b->GetPos());
                put(frame.GetPos());
                csv << ',' << c->GetRadius() << '\n';
            } else if (auto c = std::dynamic_pointer_cast<ChVisualShapeBox>(i.shape)) {
                csv << id << ",9";
                put(b->GetPos());
                put(frame.GetPos());
                put(frame.GetRot());
                put(c->GetLengths());
                csv << '\n';
            } else {
                throw std::runtime_error("unexpected body shape");
            }
        }
    for (auto& link : sys.GetLinks()) {
        auto t = std::dynamic_pointer_cast<ChLinkTSDA>(link);
        auto d = std::dynamic_pointer_cast<ChLinkDistance>(link);
        if (!link->GetVisualModel())
            continue;
        for (const auto& i : link->GetVisualModel()->GetShapeInstances()) {
            auto spring = std::dynamic_pointer_cast<ChVisualShapeSpring>(i.shape);
            csv << id << ",10," << !spring;
            put(t ? t->GetPoint1Abs() : d->GetEndPoint1Abs());
            put(t ? t->GetPoint2Abs() : d->GetEndPoint2Abs());
            if (spring)
                csv << ',' << spring->GetRadius() << ',' << spring->GetResolution() << ',' << spring->GetTurns();
            csv << '\n';
        }
    }
    s.RemoveVisualizationAssets();
    size_t left = 0;
    for (auto& b : bodies)
        left += b->GetVisualModel()->GetNumShapes();
    for (auto& link : sys.GetLinks())
        left += link->GetVisualModel() ? link->GetVisualModel()->GetNumShapes() : 0;
    csv << id << ",11," << left << '\n';
}

static std::string words(std::string line) {
    std::istringstream in(line);
    std::string out;
    for (std::string x; in >> x;)
        out += ',' + x;
    return out;
}

static void violations(int id, Suspension& s) {
    for (int side = 0; side < 2; side++) {
        std::ostringstream text;
        text << std::setprecision(17);
        auto* old = std::cout.rdbuf(text.rdbuf());
        const auto precision = std::cout.precision(17);
        s.LogConstraintViolations(static_cast<VehicleSide>(side));
        std::cout.precision(precision);
        std::cout.rdbuf(old);
        std::istringstream in(text.str());
        std::vector<std::string> lines;
        for (std::string head, values; std::getline(in, head) && std::getline(in, values);) {
            std::string name = head, type = "revolute";
            if (head.rfind("Joint ", 0) == 0) {
                const size_t at = head.find(" type: ");
                name = head.substr(6, at - 6);
                type = head.substr(at + 7);
            } else if (head.rfind("Distance constraint ", 0) == 0) {
                name = head.substr(20);
                type = "distance";
            } else {
                name = "Spindle revolute";
            }
            lines.push_back(std::to_string(id) + ",12," + std::to_string(side) + ',' + name + ',' + type + words(values));
        }
        std::sort(lines.begin(), lines.end());
        for (auto& l : lines)
            csv << l << '\n';
    }
}

int main(int argc, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    const ChCoordsys<> pose(ChVector3d(0.7, -0.4, 0.3), QuatFromAngleZ(0.4) * QuatFromAngleY(-0.05) * QuatFromAngleX(0.05));
    const double loads[4] = {0, 2000, -1000, 3500};
    // argv: csv, chassis, balancer, then a suspension and a steering per case.
    for (int id = 0; id < 3; id++)
        for (int pass = 0; pass < 2; pass++) {
            // Systems are leaked on purpose: destroying an assembly can crash inside the library.
            auto& sys = *new ChSystemNSC;
            sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
            sys.SetSolver(std::make_shared<ChSolverSparseQR>());
            sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
            auto& bench = *new Bench(&sys);
            auto chassis = ReadChassisJSON(argv[2]);
            new std::shared_ptr<ChChassis>(chassis);
            chassis->Initialize(&bench, pose, 0.0);
            chassis->SetFixed(true);
            auto steering = ReadSteeringJSON(argv[5 + 2 * id]);
            new std::shared_ptr<ChSteering>(steering);
            steering->Initialize(chassis, ChVector3d(1.5, 0.1, 0.1), QUNIT);
            std::shared_ptr<ChSubchassis> beams;
            if (id == 2) {
                beams = ReadSubchassisJSON(argv[3]);
                new std::shared_ptr<ChSubchassis>(beams);
                beams->Initialize(chassis, ChVector3d(1.3, 0, 0.4));
            }
            const size_t before = sys.GetBodies().size();
            auto part = ReadSuspensionJSON(argv[4 + 2 * id]);
            new std::shared_ptr<ChSuspension>(part);
            part->Initialize(chassis, beams, steering, ChVector3d(1.3, 0, 0.05), 4.0, -6.0);
            sys.Update(UpdateFlags::UPDATE_ALL);
            auto& s = dynamic_cast<Suspension&>(*part);
            if (pass == 0) {
                s.InitializeInertiaProperties();
                csv << id << ",0," << s.GetTemplateName() << ',' << s.IsSteerable() << ',' << s.IsIndependent() << ',' << s.GetMass()
                    << ',' << s.GetTrack() << ',' << s.getSpindleMass();
                put(s.getSpindlePos());
                csv << ',' << s.getSpindleRadius() << ',' << s.getSpindleWidth();
                put(s.getSpindleInertia());
                csv << ',' << s.getAxleInertia() << ',' << s.getCamberAngle() << ',' << s.getToeAngle() << '\n';
                for (int side = 0; side < 2; side++)
                    body(id, "spindle", side, *s.GetSpindle(static_cast<VehicleSide>(side)));
                for (auto& k : keys(s.m_susp_bodies))
                    body(id, k.name, k.side, *s.m_susp_bodies[k].body);
                const auto& c = s.m_components;
                csv << id << ",13," << c.bodies.size() << ',' << c.shafts.size() << ',' << c.joints.size() << ',' << c.bushings.size()
                    << ',' << c.tsdas.size() << ',' << c.rsdas.size() << '\n';
                if (s.IsIndependent() && id != 1)
                    for (int side = 0; side < 2; side++) {
                        csv << id << ",6," << side;
                        put(s.GetAntirollBody(static_cast<VehicleSide>(side))->GetPos());
                        csv << '\n';
                    }
                s.AddVisualizationAssets(VisualizationType::PRIMITIVES);
                std::vector<std::shared_ptr<ChBody>> own(sys.GetBodies().begin() + before, sys.GetBodies().end());
                own.erase(std::remove_if(own.begin(), own.end(), [](auto& b) { return !b->GetVisualModel(); }), own.end());
                for (int side = 0; side < 2; side++) {
                    auto spindle = std::static_pointer_cast<ChBody>(s.GetSpindle(static_cast<VehicleSide>(side)));
                    if (std::find(own.begin(), own.end(), spindle) == own.end())
                        own.push_back(spindle);
                }
                shapes(id, own, sys, s);
                for (auto& b : sys.GetBodies()) {
                    if (b->IsFixed())
                        continue;
                    const ChVector3d p = b->GetPos();
                    const double a = 37 * p.x() + 11 * p.y() + 5 * p.z() + b->GetMass();
                    const auto q = QuatFromRotVec(1e-2 * ChVector3d(std::cos(a), std::cos(2 * a + 1), std::cos(3 * a + 2)));
                    b->SetPos(p + 1e-3 * ChVector3d(std::sin(a), std::sin(2 * a + 1), std::sin(3 * a + 2)));
                    b->SetRot(q * b->GetRot());
                }
                sys.Update(UpdateFlags::UPDATE_ALL);
                violations(id, s);
                continue;
            }
            report(id, 0, *chassis, s);
            auto container = std::make_shared<ChLoadContainer>();
            sys.Add(container);
            std::shared_ptr<ChLoadBodyForce> push[2];
            for (int side = 0; side < 2; side++) {
                push[side] = std::make_shared<ChLoadBodyForce>(s.GetSpindle(static_cast<VehicleSide>(side)), VNULL, false, VNULL, false);
                container->Add(push[side]);
            }
            int step = 0;
            for (double load : loads) {
                for (int k = 0; k < 40; k++) {
                    for (int side = 0; side < 2; side++) {
                        push[side]->SetForce(ChVector3d(0, 0, load), false);
                        push[side]->SetApplicationPoint(s.GetSpindle(static_cast<VehicleSide>(side))->GetPos(), false);
                    }
                    sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
                    sys.DoStepDynamics(1e-3);
                    ++step;
                }
                report(id, step, *chassis, s);
            }
        }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -L"$build/lib" -lChrono_vehicle -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/reference"
"$tmp/reference" "$out/generic-suspension.csv" "$data/generic/chassis/Chassis.json" "$tmp/balancer.json" \
    "$data/hmmwv/suspension/HMMWV_DoubleWishboneFront_replica.json" "$data/hmmwv/steering/HMMWV_PitmanArm.json" \
    "$data/uaz/suspension/UAZBUS_FrontSAELeafspringAxle_replica.json" "$data/uaz/steering/UAZBUS_RotaryArm.json" \
    "$root/rust/tests/generic-suspension.json" "$data/hmmwv/steering/HMMWV_PitmanArm.json"
