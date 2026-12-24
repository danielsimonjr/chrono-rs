#!/usr/bin/env bash
# Usage: bash subsystem-reports.sh BUILD OUT
# The ChPart reports of real chrono_vehicle steerings, an anti-roll bar, balancers and wheel brakes, on the fixed, tilted
# chassis of suspension-queries.sh. The steerings sit at (0.9, 0.1, -0.05) m turned by 0.2 rad about Z, the others at
# (1.3, 0, 0.05) m. Cases, in the order of rust/tests/subsystem_reports.rs: see CASES below; "variant:NAME" is a data file with
# one text replacement. Output: OUT/subsystem-reports.csv. Rows start with the case index and a kind:
#  0 PopulateComponentList: numbers of bodies, shafts, joints, couples and bushings
#  1 mass properties: phase (0 at assembly, 1 at the displaced poses), GetMass, GetCOMFrame position xyz, GetInertia row by
#    row, GetTransform position xyz and quaternion wxyz (not for the brakes)
#  2 cylinder of AddVisualizationAssets(PRIMITIVES): body center xyz, both end points xyz in the world, radius
#  3 box: body center xyz, body quaternion wxyz, full dimensions xyz
#  4 segment along a link: both end points xyz in the world
#  5 number of shapes left by RemoveVisualizationAssets
#  6 LogConstraintViolations once every free body is displaced as in suspension-queries.sh: label, then the printed components
#  7 swing of the compliant balancer from the assembly under gravity, both beams turning at (0.4, 1.5, -0.3) rad/s, 60 steps of 1 ms, every 10 steps: step, side (0 left, 1
#    right), beam position xyz, quaternion wxyz, velocity xyz, angular velocity xyz (world)
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_vehicle shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
data="$root/data/vehicle"
# The case order of rust/tests/subsystem_reports.rs.
CASES="generic/steering/RackPinion.json hmmwv/steering/HMMWV_RackPinion.json generic/steering/PitmanArm.json
hmmwv/steering/HMMWV_PitmanArm.json variant:pitman-frame MAN/steering/MAN_5t_RotaryArm.json variant:rotary-frame
model:hmmwv-rigid model:hmmwv-compliant generic/antirollbar/AntirollBarRSD.json mtv/chassis/MTV_Balancer.json
variant:balancer-bushing generic/brake/BrakeShafts.json generic/brake/BrakeSimple.json"
declare -A VARIANT
VARIANT[pitman-frame]='generic/steering/PitmanArm.json|"Steering Link":|"Vehicle-Frame Inertia": true, "Steering Link":'
VARIANT[rotary-frame]='MAN/steering/MAN_5t_RotaryArm.json|"Pitman Arm":|"Vehicle-Frame Inertia": true, "Pitman Arm":'
VARIANT[balancer-bushing]='mtv/chassis/MTV_Balancer.json|"Pin Direction":  [0, 1, 0]|"Pin Direction": [1, 4, 0.5], "Bushing Data": { "Stiffness Linear": 7e6, "Stiffness Rotational": 1e5, "Damping Linear": 3e3, "Damping Rotational": 1e2, "DOF": { "Stiffness Linear": 0, "Stiffness Rotational": 500, "Damping Linear": 0, "Damping Rotational": 20 } }'
tmp=$(mktemp -d "${TMPDIR:-/tmp}/subsystem-reports.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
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
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
// The inertia properties and the component list of a part are protected.
#define protected public
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/antirollbar/ChAntirollBarRSD.h"
#include "chrono_vehicle/wheeled_vehicle/subchassis/ChBalancer.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeShafts.h"
#include "chrono_vehicle/wheeled_vehicle/steering/ChRotaryArm.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h"
#undef protected
#include "chrono_models/vehicle/hmmwv/steering/HMMWV_PitmanArmShafts.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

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


static void put(std::ostream& csv, const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void put(std::ostream& csv, const ChQuaternion<>& q) {
    csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

static void properties(std::ostream& csv, ChChassis* chassis, ChPart* part, int id, int phase) {
    chassis->UpdateInertiaProperties();
    part->UpdateInertiaProperties();
    csv << id << ",1," << phase << ',' << part->GetMass();
    put(csv, part->GetCOMFrame().GetPos());
    for (int i = 0; i < 9; i++)
        csv << ',' << part->GetInertia()(i / 3, i % 3);
    put(csv, part->GetTransform().GetPos());
    put(csv, part->GetTransform().GetRot());
    csv << '\n';
}

static void shapes(std::ostream& csv, ChSystem& sys, ChPart* part, int id) {
    part->AddVisualizationAssets(VisualizationType::PRIMITIVES);
    for (auto& body : sys.GetBodies()) {
        if (body->IsFixed() || !body->GetVisualModel())
            continue;
        for (const auto& i : body->GetVisualModel()->GetShapeInstances()) {
            const auto frame = body->GetFrameRefToAbs() * i.frame;
            if (auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(i.shape)) {
                csv << id << ",2";
                put(csv, body->GetPos());
                for (double end : {-0.5, 0.5})
                    put(csv, frame.TransformPointLocalToParent(ChVector3d(0, 0, end * c->GetHeight())));
                csv << ',' << c->GetRadius() << '\n';
            } else if (auto b = std::dynamic_pointer_cast<ChVisualShapeBox>(i.shape)) {
                csv << id << ",3";
                put(csv, frame.GetPos());
                put(csv, frame.GetRot());
                put(csv, b->GetLengths());
                csv << '\n';
            } else {
                throw std::runtime_error("unexpected body shape");
            }
        }
    }
    for (auto& link : sys.GetLinks()) {
        if (!link->GetVisualModel())
            continue;
        auto r = std::dynamic_pointer_cast<ChLinkRevoluteSpherical>(link);
        if (!r || link->GetVisualModel()->GetNumShapes() != 1 ||
            !std::dynamic_pointer_cast<ChVisualShapeSegment>(link->GetVisualShape(0)))
            throw std::runtime_error("unexpected link shape");
        csv << id << ",4";
        put(csv, r->GetPoint1Abs());
        put(csv, r->GetPoint2Abs());
        csv << '\n';
    }
    part->RemoveVisualizationAssets();
    size_t left = 0;
    for (auto& body : sys.GetBodies())
        left += !body->IsFixed() && body->GetVisualModel() ? body->GetVisualModel()->GetNumShapes() : 0;
    for (auto& link : sys.GetLinks())
        left += link->GetVisualModel() ? link->GetVisualModel()->GetNumShapes() : 0;
    csv << id << ",5," << left << '\n';
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    const ChCoordsys<> pose(ChVector3d(0.7, -0.4, 0.3), QuatFromAngleZ(0.4) * QuatFromAngleY(-0.05) * QuatFromAngleX(0.05));
    const ChVector3d mount(1.3, 0, 0.05);
    for (int c = 4; c < argc; ++c) {
        const std::string spec = argv[c];
        const int id = c - 4;
        std::cerr << "case " << id << ' ' << spec << std::endl;
        const bool swing = spec.find("balancer-bushing") != std::string::npos;
        for (int pass = 0; pass < (swing ? 2 : 1); pass++) {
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
            auto suspended = [&] {
                auto s = ReadSuspensionJSON(argv[3]);
                new std::shared_ptr<ChSuspension>(s);
                s->Initialize(chassis, nullptr, nullptr, mount, 0, 0);
                return s;
            };
            std::shared_ptr<ChPart> part;
            bool brake = false;
            std::string base = spec.substr(spec.find_last_of('/') + 1);
            if (base.find("Antiroll") != std::string::npos) {
                auto bar = ReadAntirollbarJSON(spec);
                bar->Initialize(chassis, suspended(), mount);
                part = bar;
            } else if (base.find("alancer") != std::string::npos) {
                auto b = ReadSubchassisJSON(spec);
                b->Initialize(chassis, mount);
                part = b;
            } else if (base.find("Brake") != std::string::npos) {
                auto b = ReadBrakeJSON(spec);
                b->Initialize(chassis, suspended(), LEFT);
                part = b;
                brake = true;
            } else {
                std::shared_ptr<ChSteering> s;
                if (spec.rfind("model:", 0) == 0)
                    s = std::make_shared<hmmwv::HMMWV_PitmanArmShafts>("steer", spec == "model:hmmwv-rigid");
                else
                    s = ReadSteeringJSON(spec);
                // RotaryArm::Create does not read the key: the port takes it as PitmanArm does.
                if (base == "rotary-frame.json")
                    std::dynamic_pointer_cast<ChRotaryArm>(s)->SetVehicleFrameInertiaFlag(true);
                s->Initialize(chassis, ChVector3d(0.9, 0.1, -0.05), QuatFromAngleZ(0.2));
                part = s;
            }
            new std::shared_ptr<ChPart>(part);
            sys.Update(UpdateFlags::UPDATE_ALL);
            if (pass == 1) {
                auto b = std::dynamic_pointer_cast<ChBalancer>(part);
                for (auto& beam : b->m_beam)
                    beam->SetAngVelParent(ChVector3d(0.4, 1.5, -0.3));
                for (int step = 1; step <= 60; step++) {
                    sys.DoStepDynamics(1e-3);
                    for (int side = 0; side < 2 && step % 10 == 0; side++) {
                        auto beam = b->m_beam[side];
                        csv << id << ",7," << step << ',' << side;
                        put(csv, beam->GetPos());
                        put(csv, beam->GetRot());
                        put(csv, beam->GetPosDt());
                        put(csv, beam->GetAngVelParent());
                        csv << '\n';
                    }
                }
                continue;
            }
            // Initialize has filled the list.
            const auto& list = part->m_components;
            csv << id << ",0," << list.bodies.size() << ',' << list.shafts.size() << ',' << list.joints.size() << ','
                << list.couples.size() << ',' << list.bushings.size() << '\n';
            if (brake)
                continue;
            part->InitializeInertiaProperties();
            properties(csv, chassis.get(), part.get(), id, 0);
            shapes(csv, sys, part.get(), id);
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
            properties(csv, chassis.get(), part.get(), id, 1);
            std::vector<std::string> lines;
            if (auto s = std::dynamic_pointer_cast<ChSteering>(part))
                lines = printed([&] { s->LogConstraintViolations(); });
            if (auto s = std::dynamic_pointer_cast<ChAntirollBarRSD>(part))
                lines = printed([&] { s->LogConstraintViolations(); });
            for (auto& l : lines)
                csv << id << ",6," << fields(l) << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    "$root/src/chrono_models/vehicle/hmmwv/steering/HMMWV_PitmanArmShafts.cpp" \
    -L"$build/lib" -lChrono_vehicle -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/reference"
files=()
for f in $CASES; do
    if [[ $f == variant:* ]]; then
        IFS='|' read -r source old new <<< "${VARIANT[${f#variant:}]}"
        text=$(<"$data/$source")
        [[ $text == *"$old"* ]] || { echo "$f: nothing to replace" >&2; exit 1; }
        printf '%s\n' "${text//"$old"/"$new"}" > "$tmp/${f#variant:}.json"
        files+=("$tmp/${f#variant:}.json")
    elif [[ $f == model:* ]]; then
        files+=("$f")
    else
        files+=("$data/$f")
    fi
done
"$tmp/reference" "$out/subsystem-reports.csv" "$data/generic/chassis/Chassis.json" \
    "$data/generic/suspension/DoubleWishbone.json" "${files[@]}"
