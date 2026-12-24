#!/usr/bin/env bash
# Usage: bash core-archive.sh BUILD OUT [chrono_rs.wasm | JSON_DIRECTORY]
# OUT/core-archive-{0..5}.json: ChArchiveOutJSON for six speed motor systems.
# Cases 0..2 use constant speeds. Cases 3..5 reuse layouts 2, 1 and 0 with
# a shared reversing ramp, a shifted sine and a ramp times a constant.
# OUT/cpp.csv: case, step (1..8), body index (0-based), time, position xyz,
# quaternion wxyz, world velocity xyz, world spin xyz, torque0, torque1 (zero if absent).
# OUT/core-resume-{0..5}.json: raw C++ checkpoints immediately after step 4.
# OUT/restart.csv: case 3 step 5 in C++ before and after an uncorrected reload.
# With a third argument, also load independently rewritten archives using
# ChArchiveInJSON and compare OUT/roundtrip.csv (initial, exact) and
# OUT/resume.csv (steps 5..8 after rot_offset = mrot, absolute tolerance 1e-10).
# Live exports also yield live.csv (steps 5..8), again.csv (7..8) and turns.csv
# (case 0, steps 773..776) next to the uninterrupted reference turns-cpp.csv.
# Older JSON directories containing only initial and resume archives still work.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if [[ -d ${3:-} && $3 -ef $out ]]; then
    echo "The generated and rewritten JSON directories must differ" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace chrono;
using Motor = ChLinkMotorRotationSpeed;
constexpr double dt = 1. / 128.;

void require(bool valid, const char* message) {
    if (!valid) throw std::runtime_error(message);
}

struct Scene {
    int id;
    bool edited;
    int layout() const { return id < 3 ? id : 5 - id; }
    size_t count() const { return layout() == 2 ? 3 : 2; }
    size_t fixed() const { return layout() == 1 ? 1 : 0; }
    double command(double t) const {
        if (edited) return -3.;
        switch (id) {
            case 0: return CH_PI;
            case 1: return -1.75;
            case 2: return 2.25;
            case 3: return 1. - 32. * t;
            case 4: return 2. * std::sin(16. * CH_PI * t - .25) + .375;
            case 5: return 4. - t;
            default: throw std::invalid_argument("unknown scene");
        }
    }
    std::shared_ptr<ChFunction> function() const {
        if (id == 3) return chrono_types::make_shared<ChFunctionRamp>(1., -32.);
        if (id == 4) return chrono_types::make_shared<ChFunctionSine>(2., 8., -.25, .375);
        if (id == 5) {
            auto product = chrono_types::make_shared<ChFunctionOperator>();
            product->SetOperationType(ChFunctionOperator::MUL);
            product->SetFirstOperandFunction(chrono_types::make_shared<ChFunctionRamp>(1., -.25));
            product->SetSecondOperandFunction(chrono_types::make_shared<ChFunctionConst>(4.));
            return product;
        }
        return chrono_types::make_shared<ChFunctionConst>(command(0.));
    }
    ChVector3d origin() const { return layout() == 1 ? ChVector3d(.25, -.5, .75) : VNULL; }
    ChQuaterniond rotation() const { return layout() == 1 ? ChQuaterniond(.5, .5, .5, .5) : QUNIT; }
    double mass(size_t i) const {
        return layout() == 0 || i == fixed() ? 1. : i == 2 ? 4. : 2.5;
    }
    ChVector3d inertia(size_t i) const {
        if (layout() == 0 || i == fixed()) return {1., 1., 1.};
        return i == 2 ? ChVector3d(1., 1.25, 1.5) : ChVector3d(.5, .625, .75);
    }
};

void write_system(ChSystemNSC& sys, const char* path) {
    std::ofstream file(path);
    require(file.good(), "archive output unavailable");
    {
        ChArchiveOutJSON archive(file);
        archive << CHNVP(sys);
    }
    file.close();
    require(!file.fail(), "archive write failed");
}

void save(const Scene& scene, const char* path) {
    // Scene 0 follows my_system_serialization_example in demo_CH_archive.cpp.
    ChSystemNSC sys;
    sys.SetGravityY();
    for (size_t i = 0; i < scene.count(); ++i) {
        auto body = chrono_types::make_shared<ChBody>();
        sys.AddBody(body);
        if (i == scene.fixed()) body->SetFixed(true);
        body->SetPos(scene.origin());
        body->SetRot(scene.rotation());
        body->SetMass(scene.mass(i));
        body->SetInertiaXX(scene.inertia(i));
    }
    std::shared_ptr<ChFunction> speed;
    for (size_t i = 1; i < scene.count(); ++i) {
        auto motor = chrono_types::make_shared<Motor>();
        motor->Initialize(sys.GetBodies()[0], sys.GetBodies()[i], ChFramed(scene.origin(), scene.rotation()));
        sys.AddLink(motor);
        if (!speed) speed = scene.function();
        motor->SetSpeedFunction(speed);
    }
    write_system(sys, path);
}

void read_system(ChSystemNSC& sys, const char* path) {
    sys.SetNumThreads(1);
    std::ifstream file(path);
    require(file.good(), "archive input unavailable");
    ChArchiveInJSON archive(file);
    archive >> CHNVP(sys);
}

// ChLinkMotorRotationSpeed omits its auxiliary angle from ArchiveOut.
// Record the C++ restart discrepancy separately from the initial-state replays.
void raw_restart(const char* checkpoint) {
    ChSystemNSC sys;
    read_system(sys, checkpoint);
    auto motor = std::dynamic_pointer_cast<Motor>(sys.GetLinks().at(0));
    require(motor && motor->GetAngleOffset() == 0. && sys.DoStepDynamics(dt) &&
            sys.GetChTime() == 5 * dt, "restart comparison failed");
    auto rotor = sys.GetBodies().at(1);
    std::cout << std::setprecision(17) << "restored," << sys.GetChTime() << ','
              << rotor->GetAngVelParent().z() << ',' << motor->GetMotorTorque() << ','
              << rotor->GetRot().e3() << '\n';
}

void load(const Scene& scene, const char* path, int completed, int last, const char* checkpoint) {
    ChSystemNSC sys;
    read_system(sys, path);
    const auto& bodies = sys.GetBodies();
    const auto& links = sys.GetLinks();
    require(bodies.size() == scene.count() && links.size() + 1 == scene.count(), "assembly size");
    require(sys.GetChTime() == completed * dt && (sys.GetGravitationalAcceleration() - ChVector3d(0., -9.8, 0.)).Length() < 1e-14,
            "clock or gravity");
    // Check the accumulated angle itself. A quaternion alone cannot distinguish
    // poses separated by full revolutions. The motor samples each left endpoint.
    double angle = 0.;
    for (int i = 0; i < completed; ++i) angle += scene.command(i * dt) * dt;
    for (size_t i = 0; i < bodies.size(); ++i) {
        auto& body = bodies[i];
        require(body && body->IsFixed() == (i == scene.fixed()), "fixed body");
        require(body->GetMass() == scene.mass(i) && (body->GetInertiaXX() - scene.inertia(i)).Length() == 0. &&
                body->GetInertiaXY().Length() == 0., "mass or inertia");
        require((body->GetPos() - scene.origin()).Length() < 1e-14 &&
                body->GetPosDt().Length() < 1e-14, "anchored center");
        require(body->GetChTime() == sys.GetChTime(), "body clock");
        if (completed == 0 || body->IsFixed()) {
            require((body->GetRot() - scene.rotation()).Length() < 1e-14 &&
                    body->GetAngVelParent().Length() == 0., "initial or fixed body state");
        } else {
            double sign = i == 0 ? 1. : -1.;
            auto expected = scene.rotation() * QuatFromAngleZ(sign * angle);
            auto spin = scene.rotation().Rotate(VECT_Z) * (sign * scene.command((completed - 1) * dt));
            require((body->GetRot() - expected).Length() < 1e-10 &&
                    (body->GetAngVelParent() - spin).Length() < 1e-10, "saved rotor motion");
        }
    }
    std::vector<std::shared_ptr<Motor>> motors;
    for (size_t i = 0; i < links.size(); ++i) {
        auto m = std::dynamic_pointer_cast<Motor>(links[i]);
        require(m && m->GetBody1() == bodies[0].get() && m->GetBody2() == bodies[i+1].get(), "body references");
        for (const auto& local : {m->GetFrame1Rel(), m->GetFrame2Rel()})
            require(local.GetPos().Length() < 1e-14 && (local.GetRot() - QUNIT).Length() < 1e-14, "joint frame");
        // On reload Chrono initializes the unarchived auxiliary integral to
        // zero. Verify the external writer supplied the correction, without
        // modifying the reloaded motor or changing the C++ stepping path.
        require(m->GetChTime() == sys.GetChTime(), "motor clock");
        require(m->GetAngleOffset() == m->GetMotorAngle(), "rotation offset must equal mrot");
        require(std::abs(m->GetMotorAngle() - angle) < 1e-10, "saved motor turns");
        auto speed = m->GetSpeedFunction();
        require(speed && speed->GetType() == scene.function()->GetType(), "motor function type");
        for (int step = 0; step <= last; ++step) {
            double time = step * dt;
            require(std::abs(speed->GetVal(time) - scene.command(time)) < 1e-14, "motor command");
        }
        if (i != 0)
            require(speed == motors[0]->GetSpeedFunction(), "lost shared speed function");
        motors.push_back(m);
    }

    std::cout << std::setprecision(17);
    auto field = [](double value) {
        require(std::isfinite(value), "nonfinite output");
        std::cout << ',' << value;
    };
    auto vector = [&](const ChVector3d& v) { field(v.x()); field(v.y()); field(v.z()); };
    for (int step = completed + 1; step <= last; ++step) {
        // The rotation-speed constraint samples the incoming time.
        double command = scene.command(sys.GetChTime());
        require(sys.DoStepDynamics(dt) && sys.GetChTime() == step * dt, "integration failed");
        angle += command * dt;
        for (const auto& m : motors)
            require(std::abs(m->GetMotorAngle() - angle) < 1e-10, "continued motor turns");
        if (checkpoint && step == 4) write_system(sys, checkpoint);
        for (size_t i = 1; i < bodies.size(); ++i) {
            auto relative = bodies[0]->GetAngVelParent() - bodies[i]->GetAngVelParent();
            require((relative - scene.rotation().Rotate(VECT_Z) * command).Length() < 1e-12, "relative speed");
        }
        if (last == 776 && step <= 772) continue;  // Only compare the four steps after the long checkpoint.
        for (size_t i = 0; i < bodies.size(); ++i) {
            auto& body = bodies[i];
            std::cout << scene.id << ',' << step << ',' << i;
            field(sys.GetChTime());
            vector(body->GetPos());
            auto q = body->GetRot();
            field(q.e0()); field(q.e1()); field(q.e2()); field(q.e3());
            vector(body->GetPosDt());
            vector(body->GetAngVelParent());
            field(motors[0]->GetMotorTorque());
            field(motors.size() == 2 ? motors[1]->GetMotorTorque() : 0.);
            std::cout << '\n';
        }
    }
}

int main(int argc, char** argv) {
    if (argc == 3 && std::string(argv[1]) == "restart") {
        raw_restart(argv[2]);
        return 0;
    }
    if (argc != 4 && argc != 5) return 1;
    std::string mode(argv[1]);
    Scene scene{std::stoi(argv[2]), mode == "edited-save" || mode == "edited-load"};
    if (mode == "save" || mode == "edited-save") save(scene, argv[3]);
    else if (mode == "turns" || mode == "turns-cpp")
        load(scene, argv[3], mode == "turns" ? 772 : 0, 776, nullptr);
    else {
        int completed = mode == "resume" || mode == "live" ? 4 : mode == "again" ? 6 : 0;
        load(scene, argv[3], completed, 8, argc == 5 ? argv[4] : nullptr);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
for id in {0..5}; do
    "$tmp/reference" save "$id" "$tmp/archive.json"
    sed 's/[[:blank:]]*$//' "$tmp/archive.json" > "$out/core-archive-$id.json"
done

for id in {0..5}; do
    "$tmp/reference" load "$id" "$out/core-archive-$id.json" "$tmp/checkpoint.json"
    sed 's/[[:blank:]]*$//' "$tmp/checkpoint.json" > "$out/core-resume-$id.json"
done > "$out/cpp.csv"
cp "$out/core-resume-3.json" "$out/midrun.json"
{
    echo 'run,time,spin_z,torque,rotation_z'
    awk -F, '$1 == 3 && $2 == 5 && $3 == 1 {print "continued," $4 "," $17 "," $18 "," $11}' "$out/cpp.csv"
    "$tmp/reference" restart "$out/midrun.json"
} > "$out/restart.csv"

# Report torque separately. Roundoff in relative speed is amplified by
# division by dt, particularly after resuming a multi-turn motor.
compare_steps() {
    awk -F, -v label="$1" -v start="$2" -v rows="$3" '
        NF != 19 { exit 1 }
        NR == FNR {
            if ($2 > start) {
                ++n
                for (i = 1; i <= NF; ++i) reference[n,i] = $i
            }
            next
        }
        {
            for (i = 1; i <= NF; ++i) {
                delta = $i - reference[FNR,i]
                if (delta < 0) delta = -delta
                if (i <= 17 && delta > state) state = delta
                if (i > 17 && delta > torque) torque = delta
                if (delta > 1e-10) {
                    print "C++ " label " mismatch at row " FNR ", field " i ": " $i " vs " reference[FNR,i]
                    failed = 1
                }
            }
        }
        END {
            if (n != rows || FNR != n) exit 1
            printf "%s maximum state error %.8g, maximum torque error %.8g N m\n", label, state, torque
            if (failed) exit 1
        }
    ' "$4" "$out/$1.csv"
}

verify_six() {
    local id
    for id in {0..5}; do
        "$tmp/reference" "$1" "$id" "$rewritten/core-$1-$id.json"
    done > "$out/$1.csv"
    compare_steps "$1" "$2" "$((14 * (8 - $2)))" "$out/cpp.csv"
}

if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        rewritten=$(realpath "$3")
    else
        rewritten="$out/roundtrip"
        mkdir -p "$rewritten"
        node "$(dirname "$0")/../../../rust/tests/core_archive.mjs" "$3" "$out" "$rewritten"
    fi
    for id in {0..5}; do
        "$tmp/reference" load "$id" "$rewritten/core-archive-$id.json"
    done > "$out/roundtrip.csv"
    cmp "$out/cpp.csv" "$out/roundtrip.csv"
    verify_six resume 4
    # Preserve old directory-mode calls. Any new live export requests all
    # three comparisons, preventing a partially written set from passing.
    live=("$rewritten"/core-{live,again}-*.json "$rewritten/core-turns.json")
    for file in "${live[@]}"; do
        if [[ ! -d $3 || -e $file ]]; then
            verify_six live 4
            verify_six again 6
            "$tmp/reference" turns-cpp 0 "$out/core-archive-0.json" > "$out/turns-cpp.csv"
            "$tmp/reference" turns 0 "$rewritten/core-turns.json" > "$out/turns.csv"
            compare_steps turns 772 8 "$out/turns-cpp.csv"
            break
        fi
    done
    # Verify an edited shared function against a fresh, independent C++ model.
    if [[ ! -d $3 || -f "$rewritten/edited.json" ]]; then
        "$tmp/reference" edited-save 2 "$tmp/edited.json"
        "$tmp/reference" edited-load 2 "$tmp/edited.json" > "$out/edited-cpp.csv"
        "$tmp/reference" edited-load 2 "$rewritten/edited.json" > "$out/edited-roundtrip.csv"
        cmp "$out/edited-cpp.csv" "$out/edited-roundtrip.csv"
    fi
fi
