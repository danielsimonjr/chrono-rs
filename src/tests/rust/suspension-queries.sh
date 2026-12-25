#!/usr/bin/env bash
# Usage: bash suspension-queries.sh BUILD OUT
# The queries that every ChSuspension template answers, for the data files of axle-assembly.sh: real chrono_vehicle
# suspensions read with ReadSuspensionJSON, mounted without a steering subsystem on the same fixed, tilted rigid chassis,
# with initial wheel spins 4 and -6 rad/s, then four phases of 40 steps of 1 ms with a vertical force at each spindle
# center (0, 2000, -1000 and 3500 N). Output: OUT/suspension-queries.csv. Rows start with the case index and a kind:
#  0 template: GetTemplateName, IsSteerable, IsIndependent, GetMass (after InitializeInertiaProperties), GetTrack
#  1 inertia at a step (0, 40, 80, 120, 160) after UpdateInertiaProperties: step, GetCOMFrame position xyz in the
#    subsystem frame, GetInertia row by row (9 values), GetTransform position xyz and quaternion wxyz
#  2 ReportSuspensionForce entry: step, side (0 left, 1 right), name, force, length, velocity
#  3 class getters: step, side, 0 = GetSpringForce, GetSpringLength, GetSpringDeformation or
#    1 = GetShockForce, GetShockLength, GetShockVelocity (only the templates that declare them)
# OUT/suspension-logs.csv holds the reports of the same suspensions at assembly, again after the case index and a kind:
#  0 LogConstraintViolations(side), once every free body is displaced by 1e-3 (sin a, sin(2a + 1), sin(3a + 2)) m and turned
#    by the rotation vector 1e-2 (cos a, cos(2a + 1), cos(3a + 2)) in world axes, a = 37 x + 11 y + 5 z + mass of its center
#    and mass: side, label, then the printed components (of the ChSolidAxle point-plane joint the one component of its
#    vector: the log reads five more values past its end)
#  1 LogHardpointLocations(ref = (0.1, 0.2, 0.3), inches), of the templates that declare it: inches, name, x, y, z (the
#    formula of the method over the PointId names where the name table of the class does not match its PointId)
#  2 GetAntirollBody(side) of the templates that declare it: side, center xyz of the body
#  3 cylinder of AddVisualizationAssets(PRIMITIVES): body center xyz, both end points xyz in the world, radius
#  4 shape of a spring-damper or distance link: 0 = ChVisualShapeSpring or 1 = ChVisualShapeSegment, both end points xyz in
#    the world, then radius, resolution and turns of a spring
#  5 number of shapes left by RemoveVisualizationAssets
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_vehicle shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
data="$root/data/vehicle"
# The case order of rust/tests/suspension_queries.rs.
FILES="generic/suspension/RigidSuspension.json generic/suspension/RigidPinnedAxle.json
citybus/suspension/CityBus_LeafspringAxle.json uaz/suspension/UAZBUS_RearLeafspringAxle.json
citybus/suspension/CityBus_ToeLeafspringAxle.json mtv/suspension/FMTV_ToeBarLeafSpringAxle.json
uaz/suspension/UAZBUS_RearSAELeafspringAxle.json uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json
generic/suspension/DeDionAxle.json generic/suspension/ToeBarDeDionAxle.json uaz/suspension/UAZBUS_RearPushPipeAxle.json
uaz/suspension/UAZBUS_FrontPushPipeAxle.json gclass/suspension/G500_RearAxle.json gclass/suspension/G500_FrontAxle.json
MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json
generic/suspension/SolidAxle.json generic/suspension/HendricksonPRIMAXX.json generic/suspension/DoubleWishbone.json
hmmwv/suspension/HMMWV_DoubleWishboneFront.json hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json
generic/suspension/MacPhersonStrut.json variant:univ-unit generic/suspension/ThreeLinkIRS.json
generic/suspension/SemiTrailingArm.json variant:arm-level"
# "variant:NAME" is a data file with one text replacement (source file | old text | new text), from the VARIANT table of
# axle-assembly.sh: the original files give Chrono frames that are not rotations, and the Rust tests carry the same table.
declare -A VARIANT
VARIANT[arm-level]='gator/json/Gator_SingleWishboneFront.json|"Location Upright": [ 0, 0.48, -0.02 ]|"Location Upright": [ 0, 0.48, 0 ]'
VARIANT[univ-unit]='generic/suspension/MultiLink.json|"Universal Joint Axis Chassis": [-0.272, 0.962, 0.0]|"Universal Joint Axis Chassis": [-0.28, 0.96, 0.0]'
tmp=$(mktemp -d "${TMPDIR:-/tmp}/suspension-queries.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include <map>
#include <unordered_map>
#include <functional>
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
// The inertia properties of a part are protected: ChVehicle sets them up.
#define protected public
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/ChSuspension.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChDeDionAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChDoubleWishbone.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChDoubleWishboneReduced.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChHendricksonPRIMAXX.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChMacPhersonStrut.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChMultiLink.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChPushPipeAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChRigidPanhardAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSAELeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSAEToeBarLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSemiTrailingArm.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSingleWishbone.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSolidAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSolidBellcrankThreeLinkAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSolidThreeLinkAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChThreeLinkIRS.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChToeBarDeDionAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChToeBarLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChToeBarPushPipeAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChToeBarRigidPanhardAxle.h"
#undef protected

using namespace chrono;
using namespace chrono::vehicle;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

static void v3(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void q4(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

#define SPRING_CLASSES(X) X(ChDeDionAxle) X(ChDoubleWishbone) X(ChLeafspringAxle) X(ChMacPhersonStrut) X(ChMultiLink) \
    X(ChPushPipeAxle) X(ChRigidPanhardAxle) X(ChSAELeafspringAxle) X(ChSAEToeBarLeafspringAxle) X(ChSemiTrailingArm) X(ChSolidAxle) \
    X(ChSolidBellcrankThreeLinkAxle) X(ChSolidThreeLinkAxle) X(ChThreeLinkIRS) X(ChToeBarDeDionAxle) X(ChToeBarLeafspringAxle)   \
    X(ChToeBarPushPipeAxle) X(ChToeBarRigidPanhardAxle)

static void getters(ChSuspension* s, int id, int step) {
    for (int side = 0; side < 2; ++side) {
        const VehicleSide vs = static_cast<VehicleSide>(side);
#define SPRING(T)                                                                                                      \
    if (auto p = dynamic_cast<T*>(s)) {                                                                                \
        std::cout << id << ",3," << step << ',' << side << ",0," << p->GetSpringForce(vs) << ',' << p->GetSpringLength(vs) \
                  << ',' << p->GetSpringDeformation(vs) << '\n';                                                         \
        std::cout << id << ",3," << step << ',' << side << ",1," << p->GetShockForce(vs) << ',' << p->GetShockLength(vs)  \
                  << ',' << p->GetShockVelocity(vs) << '\n';                                                             \
    }
        SPRING_CLASSES(SPRING)
        if (auto p = dynamic_cast<ChSingleWishbone*>(s))
            std::cout << id << ",3," << step << ',' << side << ",1," << p->GetShockForce(vs) << ',' << p->GetShockLength(vs)
                      << ',' << p->GetShockVelocity(vs) << '\n';
    }
}

static void report(ChChassis* chassis, ChSuspension* s, int id, int step) {
    // ChVehicle updates the chassis frame before the suspension frames.
    chassis->UpdateInertiaProperties();
    s->UpdateInertiaProperties();
    std::cout << id << ",1," << step;
    v3(s->GetCOMFrame().GetPos());
    const auto& I = s->GetInertia();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) std::cout << ',' << I(i, j);
    v3(s->GetTransform().GetPos());
    q4(s->GetTransform().GetRot());
    std::cout << '\n';
    for (int side = 0; side < 2; ++side)
        for (auto& f : s->ReportSuspensionForce(static_cast<VehicleSide>(side)))
            std::cout << id << ",2," << step << ',' << side << ',' << f.name << ',' << f.force << ',' << f.length << ','
                      << f.velocity << '\n';
    getters(s, id, step);
}

// The text that f prints, one entry per line.
template <class F>
static std::vector<std::string> printed(F f) {
    std::ostringstream text;
    text << std::setprecision(17);
    auto* old = std::cout.rdbuf(text.rdbuf());
    const auto precision = std::cout.precision(17);
    f();
    std::cout.precision(precision);
    std::cout.rdbuf(old);
    std::istringstream in(text.str());
    std::vector<std::string> lines;
    for (std::string l; std::getline(in, l);) {
        // ChMacPhersonStrut prints the fourth value of two joints on a line of its own.
        char* end;
        std::strtod(l.c_str(), &end);
        if (end != l.c_str() && !lines.empty())
            lines.back() += "  " + l;
        else
            lines.push_back(l);
    }
    return lines;
}

// A printed line as its label and numbers: the label runs to the first field that is a number after two blanks.
static std::string fields(const std::string& line) {
    const size_t start = line.find_first_not_of(' ');
    size_t at = start;
    while ((at = line.find("  ", at)) != std::string::npos) {
        const size_t next = line.find_first_not_of(' ', at);
        char* end;
        std::strtod(line.c_str() + next, &end);
        if (end != line.c_str() + next && (*end == ' ' || *end == 0))
            break;
        at = next;
    }
    std::string out = line.substr(start, at - start);
    std::istringstream in(line.substr(at));
    for (std::string x; in >> x;)
        out += ',' + x;
    return out;
}

static void xyz(std::ostream& csv, const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

template <class T>
static void hardpoints(ChSuspension* s, int id, std::ostream& csv) {
    if (auto p = dynamic_cast<T*>(s))
        for (bool inches : {false, true})
            for (auto& l : printed([&] { p->LogHardpointLocations(ChVector3d(0.1, 0.2, 0.3), inches); }))
                csv << id << ",1," << inches << ',' << fields(l) << '\n';
}

// The formula of LogHardpointLocations over the points of T under the names of its PointId.
template <class T>
static void named(ChSuspension* s, int id, std::ostream& csv, const std::string& names) {
    if (auto p = dynamic_cast<T*>(s))
        for (bool inches : {false, true}) {
            std::istringstream in(names);
            std::string name;
            for (int i = 0; i < T::NUM_POINTS; i++) {
                if (!(in >> name))
                    throw std::runtime_error("too few point names");
                csv << id << ",1," << inches << ',' << name;
                xyz(csv, ChVector3d(0.1, 0.2, 0.3) + (inches ? 1 / 0.0254 : 1.0) * p->getLocation(typename T::PointId(i)));
                csv << '\n';
            }
            if (in >> name)
                throw std::runtime_error("too many point names");
        }
}

static size_t shapes(const std::shared_ptr<ChVisualModel>& m) { return m ? m->GetNumShapes() : 0; }

static void logs(ChSystem& sys, ChSuspension* s, int id, std::ostream& csv) {
    hardpoints<ChLeafspringAxle>(s, id, csv);
    hardpoints<ChMultiLink>(s, id, csv);
    hardpoints<ChSemiTrailingArm>(s, id, csv);
    hardpoints<ChSingleWishbone>(s, id, csv);
    // The name tables of these classes do not match their PointId: ChThreeLinkIRS has nine names for fourteen points,
    // ChSolidAxle eighteen for twenty-one (both read past the end), and the two axles with a toe bar have a name
    // TIEROD_C without a point. ChRigidPanhardAxle, ChDoubleWishbone and ChMacPhersonStrut print their own names, the
    // last one SHOCK_A and SPRING_A for its points SHOCK_U and SPRING_U.
    named<ChThreeLinkIRS>(s, id, csv, "SPINDLE TA_CM UL_CM LL_CM TA_C TA_S UL_C UL_A LL_C LL_A SHOCK_C SHOCK_A SPRING_C SPRING_A");
    named<ChSolidAxle>(s, id, csv,
                       "SHOCK_A SHOCK_C KNUCKLE_L KNUCKLE_U LL_A LL_C UL_A UL_C SPRING_A SPRING_C TIEROD_K SPINDLE KNUCKLE_CM LL_CM UL_CM "
                       "BELLCRANK_TIEROD BELLCRANK_AXLE BELLCRANK_DRAGLINK DRAGLINK_C TRACKBAR_A TRACKBAR_C");
    named<ChToeBarLeafspringAxle>(s, id, csv,
                                  "SHOCK_A SHOCK_C KNUCKLE_L KNUCKLE_U KNUCKLE_DRL SPRING_A SPRING_C TIEROD_K SPINDLE KNUCKLE_CM DRAGLINK_C");
    named<ChToeBarRigidPanhardAxle>(s, id, csv,
                                    "SHOCK_A SHOCK_C KNUCKLE_L KNUCKLE_U KNUCKLE_DRL SPRING_A SPRING_C TIEROD_K SPINDLE KNUCKLE_CM DRAGLINK_C "
                                    "PANHARD_A PANHARD_C ANTIROLL_A ANTIROLL_C");
    named<ChMacPhersonStrut>(s, id, csv, "SPINDLE UPRIGHT LCA_F LCA_B LCA_U LCA_CM SHOCK_C SHOCK_U SPRING_C SPRING_U TIEROD_C TIEROD_U");
    hardpoints<ChDoubleWishbone>(s, id, csv);
    hardpoints<ChRigidPanhardAxle>(s, id, csv);
    hardpoints<ChSolidThreeLinkAxle>(s, id, csv);
    hardpoints<ChSolidBellcrankThreeLinkAxle>(s, id, csv);
    for (int side = 0; side < 2; side++)
        if (auto body = s->GetAntirollBody(static_cast<VehicleSide>(side))) {
            csv << id << ",2," << side;
            xyz(csv, body->GetPos());
            csv << '\n';
        }
    s->AddVisualizationAssets(VisualizationType::PRIMITIVES);
    for (auto& body : sys.GetBodies()) {
        if (body->IsFixed() || !body->GetVisualModel())
            continue;
        for (const auto& i : body->GetVisualModel()->GetShapeInstances()) {
            auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(i.shape);
            if (!c)
                throw std::runtime_error("a body shape that is not a cylinder");
            const auto frame = body->GetFrameRefToAbs() * i.frame;
            csv << id << ",3";
            xyz(csv, body->GetPos());
            for (double end : {-0.5, 0.5})
                xyz(csv, frame.TransformPointLocalToParent(ChVector3d(0, 0, end * c->GetHeight())));
            csv << ',' << c->GetRadius() << '\n';
        }
    }
    for (auto& link : sys.GetLinks()) {
        auto t = std::dynamic_pointer_cast<ChLinkTSDA>(link);
        auto d = std::dynamic_pointer_cast<ChLinkDistance>(link);
        if (!link->GetVisualModel())
            continue;
        for (const auto& i : link->GetVisualModel()->GetShapeInstances()) {
            auto spring = std::dynamic_pointer_cast<ChVisualShapeSpring>(i.shape);
            if (!spring && !std::dynamic_pointer_cast<ChVisualShapeSegment>(i.shape))
                throw std::runtime_error("unexpected link shape");
            csv << id << ",4," << !spring;
            xyz(csv, t ? t->GetPoint1Abs() : d->GetEndPoint1Abs());
            xyz(csv, t ? t->GetPoint2Abs() : d->GetEndPoint2Abs());
            if (spring)
                csv << ',' << spring->GetRadius() << ',' << spring->GetResolution() << ',' << spring->GetTurns();
            csv << '\n';
        }
    }
    s->RemoveVisualizationAssets();
    size_t left = 0;
    for (auto& body : sys.GetBodies())
        if (!body->IsFixed())
            left += shapes(body->GetVisualModel());
    for (auto& link : sys.GetLinks())
        left += shapes(link->GetVisualModel());
    csv << id << ",5," << left << '\n';
    for (auto& body : sys.GetBodies()) {
        if (body->IsFixed())
            continue;
        const ChVector3d p = body->GetPos();
        const double a = 37 * p.x() + 11 * p.y() + 5 * p.z() + body->GetMass();
        const auto q = QuatFromRotVec(1e-2 * ChVector3d(std::cos(a), std::cos(2 * a + 1), std::cos(3 * a + 2)));
        body->SetPos(p + 1e-3 * ChVector3d(std::sin(a), std::sin(2 * a + 1), std::sin(3 * a + 2)));
        body->SetRot(q * body->GetRot());
    }
    sys.Update(UpdateFlags::UPDATE_ALL);
    for (int side = 0; side < 2; side++)
        for (auto& l : printed([&] { s->LogConstraintViolations(static_cast<VehicleSide>(side)); })) {
            std::string row = fields(l);
            // ChSolidAxle.cpp:593-599 prints six values of the one-row point-plane violation. The five past the end of
            // the vector are whatever memory follows it and differ between runs: keep the value of the vector.
            if (row.rfind("Bell Crank point-plane,", 0) == 0)
                row = row.substr(0, row.find(',', row.find(',') + 1));
            csv << id << ",0," << side << ',' << row << '\n';
        }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    argv++;
    argc--;
    std::cout << std::setprecision(17) << std::unitbuf;
    const ChCoordsys<> pose(ChVector3d(0.7, -0.4, 0.3), QuatFromAngleZ(0.4) * QuatFromAngleY(-0.05) * QuatFromAngleX(0.05));
    const double loads[4] = {0, 2000, -1000, 3500};
    for (int k = 4; k < 2 * argc; ++k) {
        // First the reports at assembly, then the load phases on a second system.
        const int c = k / 2;
        std::cerr << "case " << c - 2 << " " << argv[c] << std::endl;
        auto& sys = *new ChSystemNSC;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto& bench = *new Bench(&sys);
        auto chassis = ReadChassisJSON(argv[1]);
        chassis->Initialize(&bench, pose, 0.0);
        chassis->SetFixed(true);
        auto susp = ReadSuspensionJSON(argv[c]);
        new std::shared_ptr<ChSuspension>(susp);
        new std::shared_ptr<ChChassis>(chassis);
        susp->Initialize(chassis, nullptr, nullptr, ChVector3d(1.3, 0, 0.05), 4.0, -6.0);
        sys.Update();
        const int id = c - 2;
        if (k % 2 == 0) {
            logs(sys, susp.get(), id, csv);
            continue;
        }
        susp->InitializeInertiaProperties();
        std::cout << id << ",0," << susp->GetTemplateName() << ',' << susp->IsSteerable() << ',' << susp->IsIndependent() << ','
                  << susp->GetMass() << ',' << susp->GetTrack() << '\n';

        report(chassis.get(), susp.get(), id, 0);
        auto container = std::make_shared<ChLoadContainer>();
        sys.Add(container);
        std::shared_ptr<ChLoadBodyForce> push[2];
        std::shared_ptr<ChSpindle> spindle[2] = {susp->GetSpindle(LEFT), susp->GetSpindle(RIGHT)};
        for (int s = 0; s < 2; ++s) {
            push[s] = std::make_shared<ChLoadBodyForce>(spindle[s], VNULL, false, VNULL, false);
            container->Add(push[s]);
        }
        int step = 0;
        for (double load : loads) {
            for (int k = 1; k <= 40; ++k) {
                for (int s = 0; s < 2; ++s) {
                    push[s]->SetForce(ChVector3d(0, 0, load), false);
                    push[s]->SetApplicationPoint(spindle[s]->GetPos(), false);
                }
                sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
                sys.DoStepDynamics(1e-3);
                ++step;
            }
            report(chassis.get(), susp.get(), id, step);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -L"$build/lib" -lChrono_vehicle -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/reference"
files=()
for f in $FILES; do
    if [[ $f == variant:* ]]; then
        IFS='|' read -r source old new <<< "${VARIANT[${f#variant:}]}"
        text=$(<"$data/$source")
        printf '%s\n' "${text//"$old"/"$new"}" > "$tmp/${f#variant:}.json"
        files+=("$tmp/${f#variant:}.json")
    else
        files+=("$data/$f")
    fi
done
"$tmp/reference" "$out/suspension-logs.csv" "$data/generic/chassis/Chassis.json" "${files[@]}" > "$out/suspension-queries.csv"
