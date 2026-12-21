#!/usr/bin/env bash
# bash archive-orbit.sh BUILD OUT [REWRITTEN_CHECKPOINT_DIR]
# Reload a displaced motor system through ChSystemNSC::solver. Paired cases
# use an angle rotor (cold) then a speed rotor (warm). ID pairs 0/1 BB,
# 2/3 ADMM, 4/5 centered speed rotors with APGD, cold then warm.
# Cases 6/7 run displaced APGD with stalled convergence and large residuals.
# Record the raw snapshots but exclude them from continuation comparisons.
# CSV columns case, restart, step, time, moving body
# position XYZ, quaternion WXYZ, velocity XYZ, spin XYZ, signed motor torque.
# The optional directory supplies corrected archive-orbit-resume-N.json files.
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
#include "chrono/solver/ChSolverBB.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/solver/ChSolverAPGD.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace chrono {
// Required for ChSystem's shared ChSolver pointer in this revision.
CH_UPCASTING(ChSolverBB, ChIterativeSolverVI)
CH_UPCASTING(ChSolverADMM, ChIterativeSolverVI)
CH_UPCASTING(ChSolverAPGD, ChIterativeSolverVI)
}

using namespace chrono;
constexpr double dt = 1. / 128.;
using Motor = ChLinkMotorRotation;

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

std::shared_ptr<ChIterativeSolverVI> settings(int id) {
    std::shared_ptr<ChIterativeSolverVI> solver;
    if (id < 2) {
        auto bb = std::make_shared<ChSolverBB>();
        bb->EnableDiagonalPreconditioner(id == 0);
        bb->SetMaxStepsArmijoLineSearch(5);
        bb->SetMaxStepsArmijoBacktrace(4);
        solver = bb;
    } else if (id < 4) {
        auto admm = std::make_shared<ChSolverADMM>();
        admm->SetRhoBilaterals(.0001);
        admm->SetTolerancePrimal(1e-13);
        admm->SetToleranceDual(1e-13);
        admm->SetStepAdjustPolicy(ChSolverADMM::NONE);
        solver = admm;
    } else {
        solver = std::make_shared<ChSolverAPGD>();
    }
    solver->SetMaxIterations(128);
    solver->SetTolerance(1e-13);
    solver->EnableWarmStart(id % 2);
    return solver;
}

void replay(const std::string& path, int id, const std::string& checkpoint, bool resume, bool rewritten) {
    ChSystemNSC sys;
    load(sys, path);
    auto solver = std::dynamic_pointer_cast<ChIterativeSolverVI>(sys.GetSolver());
    if (!solver || solver->GetType() != settings(id)->GetType() ||
        solver->GetMaxIterations() != 128 || sys.GetChTime() != (resume ? 4 * dt : 0.))
        throw std::runtime_error("solver or clock not restored");
    auto motor = std::dynamic_pointer_cast<Motor>(sys.GetLinks().at(0));
    if (!motor) throw std::runtime_error("unexpected motor");
    if (id == 4 || id % 2) {
        auto speed = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(motor);
        if (!speed) throw std::runtime_error("expected speed motor");
        if (resume && !rewritten) speed->SetAngleOffset(speed->GetMotorAngle());
        if (speed->GetAngleOffset() != speed->GetMotorAngle())
            throw std::runtime_error("incorrect angle offset");
    }
    auto field = [](double x) {
        if (!std::isfinite(x)) throw std::runtime_error("nonfinite trajectory");
        std::cout << ',' << x;
    };
    auto vec = [&](const ChVector3d& v) { field(v.x()); field(v.y()); field(v.z()); };
    auto body = sys.GetBodies().at(1 - id % 2);
    if (body->IsFixed()) throw std::runtime_error("unexpected support");
    for (int step = (resume ? 5 : 1); step <= 8; ++step) {
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (!resume && step == 4) save(sys, checkpoint);
        std::cout << id << ',' << resume << ',' << step;
        field(sys.GetChTime());
        vec(body->GetPos());
        auto q = body->GetRot();
        field(q.e0()); field(q.e1()); field(q.e2()); field(q.e3());
        vec(body->GetPosDt());
        vec(body->GetAngVelParent());
        field(motor->GetMotorTorque());
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 8; ++id) {
        ChSystemNSC sys;
        const bool balanced = id == 4 || id == 5;
        const std::string file = balanced ? "/core-archive-" : "/archive-anchor-";
        load(sys, argv[1] + (file + std::to_string(id % 2) + ".json"));
        if (balanced) {
            auto body = sys.GetBodies().at(1 - id % 2);
            // Equal Schur diagonals for all six rows, including the half-scale rotation block.
            body->SetInertiaXX(ChVector3d(body->GetMass() * .25));
            auto speed = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(sys.GetLinks().at(0));
            speed->SetSpeedFunction(chrono_types::make_shared<ChFunctionRamp>(.375, -32.));
        }
        sys.SetSolver(settings(id));
        const auto suffix = std::to_string(id) + ".json";
        const auto initial = argv[2] + ("/archive-orbit-" + suffix);
        const auto checkpoint = "/archive-orbit-resume-" + suffix;
        save(sys, initial);
        replay(initial, id, argv[2] + checkpoint, false, false);
        if (id < 6) replay(argv[argc - 1] + checkpoint, id, "", true, argc == 4);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(dirname "$0")/../../../rust/tests" "$out" "${@:3}" > "$out/cpp.csv"
for path in "$out"/archive-orbit-{,resume-}{0..7}.json; do
    sed -i 's/[[:space:]]*$//' "$path"
done
