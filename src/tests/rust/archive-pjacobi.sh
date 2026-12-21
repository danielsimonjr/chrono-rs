#!/usr/bin/env bash
# bash archive-pjacobi.sh BUILD OUT [REWRITTEN_CHECKPOINT_DIR]
# Case 0 cold, 1 warm. Case 2 uses two cold sweeps to expose residual drift.
# CSV columns are case, restart (0 live, 1 after step four), step, time,
# two free bodies (position XYZ, quaternion WXYZ, world velocity and spin),
# then signed motor torques. The optional directory supplies corrected
# archive-pjacobi-resume-{0,1}.json checkpoints to read back in C++.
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
#include "chrono/solver/ChSolverPJacobi.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace chrono {
// Required for ChSystem's shared ChSolver pointer in this revision.
CH_UPCASTING(ChSolverPJacobi, ChIterativeSolverVI)
}

using namespace chrono;
constexpr double dt = 1. / 128.;
using Motor = ChLinkMotorRotationSpeed;

void load(ChSystemNSC& sys, const std::string& path) {
    sys.SetNumThreads(1);
    std::ifstream file(path);
    if (!file) throw std::runtime_error("missing input " + path);
    ChArchiveInJSON archive(file);
    archive >> CHNVP(sys);
}

void save(ChSystemNSC& sys, const std::string& path) {
    std::ofstream file(path);
    {
        ChArchiveOutJSON archive(file);
        archive << CHNVP(sys);
    }
    file.close();
    if (!file) throw std::runtime_error("failed export");
}

void replay(const std::string& path, int id, const std::string& checkpoint, bool resume, bool rewritten) {
    ChSystemNSC sys;
    load(sys, path);
    auto solver = std::dynamic_pointer_cast<ChSolverPJacobi>(sys.GetSolver());
    if (!solver || solver->GetMaxIterations() != (id == 2 ? 2 : 28) ||
        solver->GetOmega() != .75 || sys.GetChTime() != (resume ? 4 * dt : 0.))
        throw std::runtime_error("solver or clock not restored");
    std::vector<std::shared_ptr<Motor>> motors;
    for (auto& link : sys.GetLinks()) {
        auto motor = std::dynamic_pointer_cast<Motor>(link);
        if (!motor) throw std::runtime_error("unexpected motor");
        // Raw C++ records omit the auxiliary integrated angle. Rebase
        // once. Rust corrections must already be present on import.
        if (resume && !rewritten) motor->SetAngleOffset(motor->GetMotorAngle());
        if (motor->GetAngleOffset() != motor->GetMotorAngle())
            throw std::runtime_error("incorrect angle offset");
        motors.push_back(motor);
    }
    if (motors.size() != 2 || motors[0]->GetSpeedFunction() != motors[1]->GetSpeedFunction())
        throw std::runtime_error("shared ramp not restored");
    auto field = [](double x) {
        if (!std::isfinite(x)) throw std::runtime_error("nonfinite trajectory");
        std::cout << ',' << x;
    };
    auto vec = [&](const ChVector3d& v) { field(v.x()); field(v.y()); field(v.z()); };
    for (int step = (resume ? 5 : 1); step <= 8; ++step) {
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (!resume && step == 4 && id != 2) save(sys, checkpoint);
        std::cout << id << ',' << resume << ',' << step;
        field(sys.GetChTime());
        for (int i : {1,2}) {
            auto body = sys.GetBodies().at(i);
            vec(body->GetPos());
            auto q = body->GetRot();
            field(q.e0()); field(q.e1()); field(q.e2()); field(q.e3());
            vec(body->GetPosDt());
            vec(body->GetAngVelParent());
        }
        for (auto& m : motors) field(m->GetMotorTorque());
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (int id : {0,1,2}) {
        ChSystemNSC sys;
        load(sys, argv[1]);
        auto solver = std::make_shared<ChSolverPJacobi>();
        solver->SetMaxIterations(id == 2 ? 2 : 28);
        solver->SetOmega(.75);
        solver->SetSharpnessLambda(1.);
        solver->SetTolerance(0.);
        solver->EnableWarmStart(id == 1);
        sys.SetSolver(solver);
        const auto suffix = std::to_string(id) + ".json";
        const auto initial = argv[2] + ("/archive-pjacobi-" + suffix);
        const auto checkpoint = "/archive-pjacobi-resume-" + suffix;
        save(sys, initial);
        replay(initial, id, argv[2] + checkpoint, false, false);
        if (id != 2)
            replay(argv[argc - 1] + checkpoint, id, "", true, argc == 4);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(dirname "$0")/../../../rust/tests/core-archive-3.json" "$out" "${@:3}" > "$out/cpp.csv"
for path in "$out"/archive-pjacobi-{0,1,2,resume-0,resume-1}.json; do
    sed -i 's/[[:space:]]*$//' "$path"
done
