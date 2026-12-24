#!/usr/bin/env bash
# Usage: bash archive-angle.sh BUILD OUT [chrono_rs.wasm | JSON_DIRECTORY]
# OUT/archive-angle-{0..3}.json: initial, unforced ChSystemNSC systems.
# OUT/cpp.csv: scene, step (1..12), body index, time, position XYZ, rotation
# WXYZ, velocity XYZ, world angular velocity XYZ, first and second torque.
# The second torque is zero for single-motor systems. A third argument also
# checks C++ replay of four independently rewritten documents.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/archive-angle.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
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
constexpr double dt = 1. / 128.;

std::shared_ptr<ChFunction> command(int id) {
    switch (id) {
        // A nonzero offset and initial phase activate the recovery clamp.
        case 0: return chrono_types::make_shared<ChFunctionConst>(-.0625);
        // Adding one turn changes the signed Jacobian but not Ct.
        case 1: return chrono_types::make_shared<ChFunctionRamp>(CH_2PI, 1.5);
        // Angle and speed motors share this reversing command by reference.
        case 2: return chrono_types::make_shared<ChFunctionSine>(.125, 8., -.25, .03125);
        default: {
            auto p = chrono_types::make_shared<ChFunctionOperator>();
            p->SetOperationType(ChFunctionOperator::MUL);
            p->SetFirstOperandFunction(chrono_types::make_shared<ChFunctionRamp>(1., -64.));
            p->SetSecondOperandFunction(chrono_types::make_shared<ChFunctionConst>(.125));
            return p;
        }
    }
}

void save_json(ChSystemNSC& sys, const char* path) {
    std::ofstream out(path);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    ChArchiveOutJSON archive(out);
    archive << CHNVP(sys);
}

void save(int id, const char* path, bool anchors) {
    ChSystemNSC sys;
    sys.SetGravityY();
    if (id == 1) sys.SetMaxPenetrationRecoverySpeed(.375);
    if (anchors && id == 2) sys.SetMaxPenetrationRecoverySpeed(.01);
    const ChFramed pivot = id == 1 ? ChFramed({.25, -.5, .75}, {.5, .5, .5, .5}) : ChFramed();
    int count = id < 2 ? 2 : 3;
    for (int i = 0; i < count; ++i) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetPos(pivot.GetPos());
        body->SetRot(pivot.GetRot());
        body->SetFixed(i == (id == 1 ? 1 : 0));
        if (anchors) {
            // Nonzero local markers on the support and the driven bodies.
            ChVector3d arm = body->IsFixed() ? ChVector3d(-.375,.125,.25)
                             : i == 2 ? ChVector3d(-.125,.375,.0625)
                                      : ChVector3d(.25,-.125,0.);
            body->SetPos(pivot.TransformPointLocalToParent(arm));
            body->SetMass(i == 2 ? 1.5 : 2.);
        }
        body->SetInertiaXX({.5, .625, i == 2 ? 1.5 : .75});
        sys.AddBody(body);
    }
    auto f = command(id);
    if (anchors && id == 1) f = chrono_types::make_shared<ChFunctionRamp>(1.5,-32.);
    const double offsets[] = {.125, .0625, .00390625, -.125};
    for (int i = 1; i < count; ++i) {
        std::shared_ptr<ChLinkMotorRotation> motor;
        if ((id == 2 && i == 2) || (anchors && id == 1)) {
            auto speed = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
            speed->SetSpeedFunction(f);
            motor = speed;
        } else {
            auto angle = chrono_types::make_shared<ChLinkMotorRotationAngle>();
            angle->SetAngleFunction(f);
            angle->SetAngleOffset(i == 1 ? offsets[id] : .0625);
            motor = angle;
        }
        motor->Initialize(sys.GetBodies()[0], sys.GetBodies()[i], pivot);
        sys.AddLink(motor);
    }
    save_json(sys, path);
}

void run(int id, const char* path, const std::string& mode, const char* checkpoint) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    std::ifstream in(path);
    if (!in) throw std::runtime_error("missing JSON");
    ChArchiveInJSON archive(in);
    archive >> CHNVP(sys);
    std::vector<std::shared_ptr<ChLinkMotorRotation>> motors;
    for (const auto& link : sys.GetLinks()) {
        auto motor = std::dynamic_pointer_cast<ChLinkMotorRotation>(link);
        if (!motor || (!motors.empty() && motor->GetMotorFunction() != motors[0]->GetMotorFunction()))
            throw std::runtime_error("unexpected link or lost function alias");
        // Speed loses its auxiliary phase on C++ reload. Angle instead
        // stores a command offset which must remain unchanged.
        if (mode == "corrected") {
            if (auto speed = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(motor))
                speed->SetAngleOffset(speed->GetMotorAngle());
        }
        motors.push_back(motor);
    }
    if (motors.size() != (id < 2 ? 1 : 2) || sys.GetBodies().size() != motors.size() + 1)
        throw std::runtime_error("assembly size");
    std::cout << std::setprecision(17);
    auto vector = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    int start = mode == "run" || mode == "checkpoint" ? 0 : mode == "again" ? 118 : 112;
    int last = mode == "run" ? 12 : 124;
    if (sys.GetChTime() != start * dt) throw std::runtime_error("invalid clock");
    for (int step = start + 1; step <= last; ++step) {
        if (!sys.DoStepDynamics(dt) || sys.GetChTime() != dt * step)
            throw std::runtime_error("step failed");
        if (mode == "checkpoint" && step <= 112) {
            if (step == 112) save_json(sys, checkpoint);
            continue;
        }
        int i = 0;
        for (const auto& b : sys.GetBodies()) {
            std::cout << id << ',' << step << ',' << i++ << ',' << sys.GetChTime();
            vector(b->GetPos());
            auto q = b->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            vector(b->GetPosDt());
            vector(b->GetAngVelParent());
            std::cout << ',' << motors[0]->GetMotorTorque() << ','
                      << (motors.size() == 2 ? motors[1]->GetMotorTorque() : 0.) << '\n';
        }
    }
}

int main(int argc, char** argv) {
    if (argc != 4 && argc != 5) return 1;
    int id = std::stoi(argv[2]);
    if (std::string(argv[1]) == "save") save(id, argv[3], false);
    else if (std::string(argv[1]) == "anchor") save(id, argv[3], true);
    else run(id, argv[3], argv[1], argc == 5 ? argv[4] : nullptr);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
# archive-restart.sh sources this setup to use identical C++ scenes and solver.
if [[ ${BASH_SOURCE[0]} != "$0" ]]; then
    return
fi
for id in {0..3}; do
    "$tmp/reference" save "$id" "$tmp/archive.json"
    sed 's/[[:blank:]]*$//' "$tmp/archive.json" > "$out/archive-angle-$id.json"
    "$tmp/reference" run "$id" "$out/archive-angle-$id.json"
done > "$out/cpp.csv"

if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        rewritten=$(realpath "$3")
    else
        rewritten="$out/roundtrip"
        mkdir -p "$rewritten"
        node "$(dirname "$0")/../../../rust/tests/archive_angle.mjs" "$3" "$out" "$rewritten"
    fi
    for id in {0..3}; do
        "$tmp/reference" run "$id" "$rewritten/archive-angle-$id.json"
    done > "$out/roundtrip.csv"
    cmp "$out/cpp.csv" "$out/roundtrip.csv"
fi
