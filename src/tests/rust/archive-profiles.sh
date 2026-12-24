#!/usr/bin/env bash
# Usage: bash archive-profiles.sh BUILD OUT [chrono_rs.wasm | JSON_DIRECTORY]
# cpp.csv: profile, edited, step, incoming time, command and derivatives 1..3,
# then outgoing qw, qz, world wz, torque for scaled speed, angle and speed.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
if [[ -d ${3:-} && $3 -ef $out ]]; then
    echo "The generated and rewritten JSON directories must differ" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/archive-profiles.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionPoly23.h"
#include "chrono/functions/ChFunctionPoly345.h"
#include "chrono/functions/ChFunctionCycloidal.h"
#include "chrono/functions/ChFunctionConstAcc.h"
#include "chrono/functions/ChFunctionSequence.h"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
constexpr double dt = 1. / 128.;

std::shared_ptr<ChFunction> profile(int id) {
    switch (id) {
        case 0: {
            auto f = chrono_types::make_shared<ChFunctionPoly>();
            f->SetCoefficients({0., -.25, 4., -8.});
            return f;
        }
        case 1: return chrono_types::make_shared<ChFunctionPoly23>(.0625, .015625, .109375);
        case 2: return chrono_types::make_shared<ChFunctionPoly345>(.0625, .125);
        case 3: return chrono_types::make_shared<ChFunctionCycloidal>(.0625, .125);
        default: return chrono_types::make_shared<ChFunctionConstAcc>(.0625, .25, .75, .125);
    }
}

void edit(int id, ChFunction& f) {
    switch (id) {
        case 0: dynamic_cast<ChFunctionPoly&>(f).SetCoefficients({0., .125, -2.}); break;
        case 1: dynamic_cast<ChFunctionPoly23&>(f).SetAmplitude(-.03125); break;
        case 2: dynamic_cast<ChFunctionPoly345&>(f).SetHeight(-.03125); break;
        case 3: dynamic_cast<ChFunctionCycloidal&>(f).SetHeight(-.03125); break;
        default: dynamic_cast<ChFunctionConstAcc&>(f).SetDisplacement(-.03125);
    }
}

void save(int id, const char* path) {
    std::ofstream out(path);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    ChArchiveOutJSON archive(out);
    if (id == 5) {
        ChFunctionSequence sequence;
        auto poly = profile(0);
        sequence.InsertFunct(poly, .25);
        for (int i = 1; i < 5; ++i) sequence.InsertFunct(profile(i), .25);
        sequence.InsertFunct(poly, .25);
        archive << CHNVP(sequence);
        return;
    }
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration(VNULL);
    for (int i = 0; i <= 3; ++i) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetFixed(i == 0);
        body->SetInertiaXX({1., 1., 0.5 + 0.25 * i});
        sys.AddBody(body);
    }
    auto f = profile(id);
    auto scaled = chrono_types::make_shared<ChFunctionOperator>();
    scaled->SetOperationType(ChFunctionOperator::MUL);
    scaled->SetFirstOperandFunction(f);
    scaled->SetSecondOperandFunction(chrono_types::make_shared<ChFunctionConst>(-2.));
    for (int i = 1; i <= 3; ++i) {
        std::shared_ptr<ChLinkMotorRotation> link;
        if (i == 2) {
            auto angle = chrono_types::make_shared<ChLinkMotorRotationAngle>();
            angle->SetAngleFunction(f);
            link = angle;
        } else {
            auto speed = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
            speed->SetSpeedFunction(i == 1 ? scaled : f);
            link = speed;
        }
        link->Initialize(sys.GetBodies()[0], sys.GetBodies()[i], ChFramed());
        sys.AddLink(link);
    }
    archive << CHNVP(sys);
}

void run(int id, const char* path, int edited, bool apply) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("missing JSON");
    ChArchiveInJSON archive(in);
    if (id == 5) {
        ChFunctionSequence sequence;
        archive >> CHNVP(sequence);
        if (sequence.GetFunction(1) != sequence.GetFunction(6)) throw std::runtime_error("sequence alias");
        for (int i = 0; i < 6; ++i) {
            auto f = profile(i % 5);
            for (int j = 0; j < 18; ++j) {
                double t = j * dt, x = i * .25 + t;
                if (sequence.GetVal(x) != f->GetVal(t) || sequence.GetDer(x) != f->GetDer(t) ||
                    sequence.GetDer2(x) != f->GetDer2(t)) throw std::runtime_error("sequence profile");
            }
        }
        return;
    }
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    archive >> CHNVP(sys);
    std::vector<std::shared_ptr<ChLinkMotorRotation>> motors;
    for (auto& link : sys.GetLinks()) motors.push_back(std::dynamic_pointer_cast<ChLinkMotorRotation>(link));
    if (motors.size() != 3 || !motors[0] || !motors[1] || !motors[2]) throw std::runtime_error("motors");
    auto scaled = std::dynamic_pointer_cast<ChFunctionOperator>(motors[0]->GetMotorFunction());
    auto f = motors[1]->GetMotorFunction();
    if (!scaled || !f || f != scaled->GetFirstOperandFunction() || f != motors[2]->GetMotorFunction())
        throw std::runtime_error("motor alias");
    if (apply && edited) edit(id, *f);
    std::cout << std::setprecision(17);
    for (int step = 1; step <= 18; ++step) {
        const double t = sys.GetChTime();
        std::cout << id << ',' << edited << ',' << step << ',' << t << ',' << f->GetVal(t)
                  << ',' << f->GetDer(t) << ',' << f->GetDer2(t) << ',' << f->GetDer3(t);
        if (!sys.DoStepDynamics(dt) || sys.GetChTime() != step * dt) throw std::runtime_error("step");
        for (int i = 0; i < 3; ++i) {
            auto body = sys.GetBodies()[i + 1];
            auto q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e3() << ',' << body->GetAngVelParent().z()
                      << ',' << motors[i]->GetMotorTorque();
        }
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    if (argc != 5) return 1;
    const std::string mode = argv[1];
    const int id = std::stoi(argv[2]);
    if (mode == "save") save(id, argv[3]);
    else run(id, argv[3], std::stoi(argv[4]), mode == "edit");
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"

for id in {0..5}; do
    file="$out/archive-profiles-$id.json"
    "$tmp/reference" save "$id" "$tmp/archive.json" 0
    sed 's/[[:blank:]]*$//' "$tmp/archive.json" > "$file"
    "$tmp/reference" edit "$id" "$file" 0
    if (( id != 5 )); then "$tmp/reference" edit "$id" "$file" 1; fi
done > "$out/cpp.csv"
awk -F, 'NF != 20 || tolower($0) ~ /nan|inf/ { exit 1 } END { if (NR != 180) exit 1 }' "$out/cpp.csv"

if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        rewritten=$(realpath "$3")
    else
        rewritten="$out/roundtrip"
        mkdir -p "$rewritten"
        node "$(dirname "$0")/../../../rust/tests/archive_profiles.mjs" "$3" "$out" "$rewritten"
    fi
    for id in {0..4}; do
        for edited in 0 1; do
            "$tmp/reference" load "$id" "$rewritten/archive-profiles-$id-$edited.json" "$edited"
        done
    done > "$out/roundtrip.csv"
    "$tmp/reference" load 5 "$rewritten/archive-profiles-5.json" 0
    cmp "$out/cpp.csv" "$out/roundtrip.csv"
fi
