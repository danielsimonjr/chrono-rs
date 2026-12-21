#!/usr/bin/env bash
# Usage: bash solver-lumped-archive.sh BUILD OUT [REWRITTEN_DIR]
# Verify CUSTOM by-value and owning pointer records, then supply diagonal_M separately.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

cat > "$tmp/archive.cpp" <<'CPP'
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/solver/ChSolverLumpedPSOR.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <type_traits>
using namespace chrono;

template<class T>
std::string save(T& solver) {
    std::ostringstream out;
    {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(solver);
    }
    return out.str();
}

template<class T>
void replay(int id, int argc, char** argv) {
    constexpr bool psor = std::is_same_v<T, ChSolverLumpedPSOR>;
    bool pointer = id % 2;
    auto original = std::make_shared<T>();
    original->diagonal_M.resize(3);
    original->diagonal_M << 9., 8., 7.;
    original->SetVerbose(id == 1 || id == 2);
    if constexpr (psor) {
        if (id) {
            original->SetMaxIterations(5 + id);
            original->SetOmega(.5 + id / 8.);
            original->SetSharpnessLambda(.5 + id / 16.);
            original->SetTolerance(id == 3 ? .01 : 0.);
            original->EnableWarmStart(id > 1);
            original->SetRecordViolation(true);
        }
    }
    auto json = pointer ? save(original) : save(*original);
    auto name = "/solver-lumped-archive-" + std::to_string(id + 4*int(psor)) + ".json";
    if (argc == 2)
        std::ofstream(std::string(argv[1]) + name) << json;
    std::ifstream in(std::string(argv[argc-1]) + name);
    if (!in)
        throw std::runtime_error("Missing archive " + name);
    ChArchiveInJSON archive(in);
    std::shared_ptr<T> solver;
    if (pointer) {
        archive >> CHNVP(solver);
    } else {
        solver = std::make_shared<T>();
        archive >> CHNVP(*solver, "solver");
    }
    if (!solver || solver->GetTypeAsString() != "CUSTOM" || solver->diagonal_M.size() != 0)
        throw std::runtime_error("Unexpected restored settings " + name);
    if ((pointer ? save(solver) : save(*solver)) != json)
        throw std::runtime_error("Changed fields " + name);
    const ChSolver& base = *solver;
    std::cout << psor << ',' << id << ',' << base.IsIterative() << ',' << base.IsDirect()
              << ',' << base.SolveRequiresMatrix();
    solver->SetVerbose(false);
    ChVariablesGeneric a(2), b(1);
    ChConstraintTwoGeneric row(&a, &b);
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    a.GetMass().setIdentity();
    b.GetMass().setIdentity();
    a.GetInvMass().setIdentity();
    b.GetInvMass().setIdentity();
    a.Force() << -3., 2.;
    b.Force() << 5.;
    sys.InsertVariables(&a);
    sys.InsertVariables(&b);
    row.SetMode(ChConstraint::Mode::LOCK);
    row.Get_Cq_a() << 1., .5;
    row.Get_Cq_b() << -1.;
    row.SetRightHandSide(.25);
    row.SetComplianceTerm(.125);
    row.SetLagrangeMultiplier(-.25);
    sys.InsertConstraint(&row);
    sys.EndInsertion();
    solver->diagonal_M.resize(3);
    solver->diagonal_M << 1.5, 3., 5.;
    double error = solver->Solve(sys);
    std::cout << ',' << error << ',' << a.State()(0) << ',' << a.State()(1) << ',' << b.State()(0)
              << ',' << row.GetLagrangeMultiplier();
    if constexpr (psor) {
        if (solver->GetError() != error || !solver->GetViolationHistory().empty())
            throw std::runtime_error("Unexpected recording state");
        std::cout << ',' << solver->GetIterations() << ',' << solver->GetMaxIterations() << ','
                  << solver->GetTolerance() << ',' << solver->GetOmega() << ',' << solver->GetSharpnessLambda();
    }
    std::cout << '\n';
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 4; ++id) replay<ChSolverLumped>(id, argc, argv);
    for (int id = 0; id < 4; ++id) replay<ChSolverLumpedPSOR>(id, argc, argv);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/archive.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/archive"
"$tmp/archive" "$out" "${@:3}" > "$out/cpp.csv"
if [[ $# == 2 ]]; then
    sed -i 's/[[:blank:]]*$//' "$out"/solver-lumped-archive-*.json
fi
