#!/usr/bin/env bash
# bash archive-settings.sh BUILD OUT [EDITED_DIR]
# Re-export the shared ramp model with five solvers and a separate tracked HHT.
# An optional edited directory must contain the same archives after increasing
# the solver iteration cap by 10 and the HHT cap by 3.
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
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include <fstream>
#include <stdexcept>

using namespace chrono;
// This Chrono release registers the PSOR upcast only. Register the other
// concrete solver pointers before loading through ChSystem::solver.
namespace chrono {
CH_UPCASTING(ChSolverADMM, ChIterativeSolverVI)
CH_UPCASTING(ChSolverAPGD, ChIterativeSolverVI)
CH_UPCASTING(ChSolverBB, ChIterativeSolverVI)
CH_UPCASTING(ChSolverPJacobi, ChIterativeSolverVI)
}
std::shared_ptr<ChIterativeSolverVI> make_solver(int id) {
    switch (id) {
        case 0: return std::make_shared<ChSolverADMM>();
        case 1: return std::make_shared<ChSolverAPGD>();
        case 2: return std::make_shared<ChSolverBB>();
        case 3: return std::make_shared<ChSolverPJacobi>();
        case 4: return std::make_shared<ChSolverPSOR>();
        default: throw std::runtime_error("invalid case");
    }
}

void save(const char* original, const std::string& path, int id) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    {
        std::ifstream input(original);
        if (!input) throw std::runtime_error("missing input model");
        ChArchiveInJSON archive(input);
        archive >> CHNVP(sys);
    }
    auto solver = make_solver(id);
    solver->SetMaxIterations(17 + id);
    solver->SetTolerance(.00025);
    solver->SetOmega(.875);
    solver->SetSharpnessLambda(.75);
    solver->EnableWarmStart(id % 2);
    sys.SetSolver(solver);
    auto solver_ref = sys.GetSolver();
    // ChSystem does not serialize its timestepper. Store it independently.
    auto timestepper = std::make_shared<ChTimestepperHHT>(&sys);
    timestepper->SetAlpha(-.125);
    timestepper->SetMaxIters(6 + id);
    timestepper->SetRelTolerance(1e-5);
    timestepper->SetAbsTolerances(1e-8, 2e-8);
    auto timestepper_ref = timestepper;
    std::ofstream output(path);
    {
        ChArchiveOutJSON archive(output);
        archive << CHNVP(sys) << CHNVP(solver_ref) << CHNVP(timestepper) << CHNVP(timestepper_ref);
    }
    output.close();
    if (!output) throw std::runtime_error("cannot write archive");
}

void check(const std::string& path, int id, bool edited) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    std::shared_ptr<ChSolver> solver_ref;
    std::shared_ptr<ChTimestepperHHT> timestepper, timestepper_ref;
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot read archive");
    ChArchiveInJSON archive(input);
    archive >> CHNVP(sys) >> CHNVP(solver_ref) >> CHNVP(timestepper) >> CHNVP(timestepper_ref);
    auto solver = std::dynamic_pointer_cast<ChIterativeSolverVI>(sys.GetSolver());
    auto motor = [&](size_t i) { return std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(sys.GetLinks().at(i)); };
    if (!solver || solver_ref != sys.GetSolver() || solver->GetType() != make_solver(id)->GetType() ||
        solver->GetMaxIterations() != 17 + id + (edited ? 10 : 0) || solver->GetOmega() != .875 ||
        !timestepper || timestepper_ref != timestepper || timestepper->GetAlpha() != -.125 ||
        timestepper->GetMaxIters() != 6 + id + (edited ? 3 : 0) ||
        !motor(0) || !motor(1) || motor(0)->GetSpeedFunction() != motor(1)->GetSpeedFunction())
        throw std::runtime_error("settings or identity mismatch in " + path);
}

int main(int argc, char** argv) {
    for (int id = 0; id < 5; ++id) {
        auto suffix = "/archive-settings-" + std::to_string(id) + ".json";
        save(argv[1], argv[2] + suffix, id);
        check(argv[2] + suffix, id, false);
        if (argc == 4) check(argv[3] + suffix, id, true);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(dirname "$0")/../../../rust/tests/core-archive-3.json" "$out" "${@:3}"
for path in "$out"/archive-settings-{0..4}.json; do
    sed -i 's/[[:space:]]*$//' "$path"
done
