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
#  4 LogConstraintViolations: side, then every number that it prints, with every free body of the assembled state moved
#    by a closed-form offset of its position (dp = 1e-3 (sin(3x + y), cos(2y - z), sin(xz + 1)) and a turn by the
#    rotation vector 1e-3 (cos x, sin(y + z), cos(xy)) applied on the left) and the system updated; the state is then
#    restored before the first step (ChSolidAxle: without the five numbers read past the end of a vector, see below)
#  5 LogHardpointLocations(0, false) entry: name, x, y, z in the suspension frame (left side)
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
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include <map>
#include <unordered_map>
#include <functional>
#include "chrono/core/ChRotation.h"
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

// Every number of a captured text, in order.
static std::vector<std::string> numbers(const std::string& text) {
    std::vector<std::string> out;
    std::istringstream in(text);
    std::string word;
    while (in >> word) {
        char* end = nullptr;
        std::strtod(word.c_str(), &end);
        if (end && *end == '\0' && end != word.c_str()) out.push_back(word);
    }
    return out;
}

template <class F>
static std::string capture(F f) {
    std::ostringstream text;
    text << std::setprecision(17);
    auto* old = std::cout.rdbuf(text.rdbuf());
    f();
    std::cout.rdbuf(old);
    return text.str();
}

#define SPRING_CLASSES(X) X(ChDeDionAxle) X(ChDoubleWishbone) X(ChLeafspringAxle) X(ChMacPhersonStrut) X(ChMultiLink) \
    X(ChPushPipeAxle) X(ChRigidPanhardAxle) X(ChSAELeafspringAxle) X(ChSAEToeBarLeafspringAxle) X(ChSemiTrailingArm) X(ChSolidAxle) \
    X(ChSolidBellcrankThreeLinkAxle) X(ChSolidThreeLinkAxle) X(ChThreeLinkIRS) X(ChToeBarDeDionAxle) X(ChToeBarLeafspringAxle)   \
    X(ChToeBarPushPipeAxle) X(ChToeBarRigidPanhardAxle)
#define HARDPOINT_CLASSES(X) SPRING_CLASSES(X) X(ChHendricksonPRIMAXX) X(ChSingleWishbone)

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

int main(int argc, char** argv) {
    std::cout << std::setprecision(17) << std::unitbuf;
    const ChCoordsys<> pose(ChVector3d(0.7, -0.4, 0.3), QuatFromAngleZ(0.4) * QuatFromAngleY(-0.05) * QuatFromAngleX(0.05));
    const double loads[4] = {0, 2000, -1000, 3500};
    for (int c = 2; c < argc; ++c) {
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
        susp->InitializeInertiaProperties();
        std::cout << id << ",0," << susp->GetTemplateName() << ',' << susp->IsSteerable() << ',' << susp->IsIndependent() << ','
                  << susp->GetMass() << ',' << susp->GetTrack() << '\n';

        // Constraint violations of a moved state.
        {
            std::vector<std::shared_ptr<ChBody>> bodies;
            for (auto& b : sys.GetBodies())
                if (!b->IsFixed()) bodies.push_back(b);
            std::vector<ChCoordsys<>> saved;
            for (auto& b : bodies) {
                saved.push_back(b->GetCoordsys());
                const ChVector3d p = b->GetPos();
                const double x = p.x(), y = p.y(), z = p.z();
                const ChVector3d dp = 1e-3 * ChVector3d(std::sin(3 * x + y), std::cos(2 * y - z), std::sin(x * z + 1));
                const ChVector3d rv = 1e-3 * ChVector3d(std::cos(x), std::sin(y + z), std::cos(x * y));
                b->SetPos(p + dp);
                b->SetRot(QuatFromRotVec(rv) * b->GetRot());
            }
            sys.Update();
            for (int side = 0; side < 2; ++side) {
                const auto text = capture([&] { susp->LogConstraintViolations(static_cast<VehicleSide>(side)); });
                auto values = numbers(text);
                // ChSolidAxle.cpp:593-599 prints C(0) to C(5) of the bell crank point-plane joint, which has one row: the
                // last five numbers are read past the end of the vector and change from run to run.
                if (dynamic_cast<ChSolidAxle*>(susp.get())) values.resize(values.size() - 5);
                std::cout << id << ",4," << side;
                for (auto& n : values) std::cout << ',' << n;
                std::cout << '\n';
            }
            for (size_t i = 0; i < bodies.size(); ++i) bodies[i]->SetCoordsys(saved[i]);
            sys.Update();
        }
        {
            std::string text;
#define HARDPOINTS(T) \
    if (auto p = dynamic_cast<T*>(susp.get())) text = capture([&] { p->LogHardpointLocations(VNULL, false); });
            HARDPOINT_CLASSES(HARDPOINTS)
            std::istringstream in(text);
            std::string line;
            while (std::getline(in, line)) {
                std::istringstream words(line);
                std::vector<std::string> w;
                std::string s;
                while (words >> s) w.push_back(s);
                if (w.size() < 4) continue;
                std::string name = w[0];
                for (size_t k = 1; k + 3 < w.size(); ++k) name += " " + w[k];
                std::cout << id << ",5," << name << ',' << w[w.size() - 3] << ',' << w[w.size() - 2] << ',' << w[w.size() - 1] << '\n';
            }
        }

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
"$tmp/reference" "$data/generic/chassis/Chassis.json" "${files[@]}" > "$out/suspension-queries.csv"
