#!/usr/bin/env bash
# Usage: bash solver-archive.sh BUILD OUT [REWRITTEN_DIR]
# A rewrite directory contains solver-archive-0.json through solver-archive-4.json.
set -euo pipefail
case "${SOLVER_ARCHIVE:-ADMM}" in
    ADMM) prefix=solver-archive ;;
    BB) prefix=solver-bb-archive ;;
    APGD) prefix=solver-apgd-archive ;;
    PJACOBI) prefix=solver-pjacobi-archive ;;
    PSOR) prefix=solver-psor-archive ;;
    *) echo "Expected ADMM, BB, APGD, PJACOBI or PSOR" >&2; exit 1 ;;
esac
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

cat > "$tmp/solver.cpp" <<'CPP'
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChConstraintContactNormal.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
using namespace chrono;

#if PJACOBI_ARCHIVE
using Solver = ChSolverPJacobi;
#elif PSOR_ARCHIVE
using Solver = ChSolverPSOR;
#elif APGD_ARCHIVE
using Solver = ChSolverAPGD;
#elif BB_ARCHIVE
using Solver = ChSolverBB;
#else
using Solver = ChSolverADMM;
#endif

template<class T>
std::string save(T& solver) {
    std::ostringstream out;
    {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(solver);
    }
    return out.str();
}

void configure(Solver& solver, int id) {
    if (!id)
        return;
    solver.SetVerbose(id % 2);
    solver.SetMaxIterations(17 + 7*id);
    solver.EnableWarmStart(id > 2);
    solver.SetTolerance(.00025 * id);
    solver.SetOmega(.5 + id / 8.);
    solver.SetSharpnessLambda(.5 + id / 16.);
#if APGD_ARCHIVE || PJACOBI_ARCHIVE || PSOR_ARCHIVE
    // This inherited setting is omitted by ChIterativeSolverVI::ArchiveOut.
    solver.EnableDiagonalPreconditioner(false);
#elif BB_ARCHIVE
    solver.EnableDiagonalPreconditioner(id % 2 == 0);
    solver.SetMaxStepsArmijoLineSearch(id - 1);
    solver.SetMaxStepsArmijoBacktrace(4 - id);
#else
    solver.SetDiagonalPreconditioner(id != 3);
    solver.SetRho(.125 * id);
    solver.SetRhoBilaterals(.0005 * id);
    solver.SetSigma(.000125 * id);
    solver.SetStepAdjustEach(1 + id);
    solver.SetStepAdjustThreshold(1. + id / 8.);
    solver.SetStepAdjustMaxfactor(5. + id);
    solver.SetTolerancePrimal(.0001 * id);
    solver.SetToleranceDual(.0002 * id);
    solver.SetStepAdjustPolicy(static_cast<ChSolverADMM::AdmmStepType>(id - 1));
    // Neither acceleration nor the recording switch is serialized.
    solver.SetAcceleration(ChSolverADMM::NESTEROV);
#endif
    solver.SetRecordViolation(true);
}

// Supply the descriptor separately after a fresh load, including warm state.
void solve(Solver& s) {
    ChVariablesGeneric a(3), b(3);
    ChConstraintTwoGeneric joint(&a, &b);
    ChConstraintContactNormal normal;
    ChConstraintContactTangential u, v;
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    a.GetMass().setIdentity();
    a.GetInvMass().setIdentity();
    b.GetMass().setIdentity();
    b.GetMass() *= 2.;
    b.GetInvMass().setIdentity();
    b.GetInvMass() *= .5;
    a.Force() << -2., 1., -.5;
    b.Force() << 1., -2., .5;
    a.State() << -.25, .5, -.125;
    b.State() << .75, -.25, 0.;
    sys.InsertVariables(&a);
    sys.InsertVariables(&b);
    joint.SetMode(ChConstraint::Mode::LOCK);
    joint.Get_Cq_a() << 1., 0., 0.;
    joint.Get_Cq_b() << 0., 1., 0.;
    joint.SetRightHandSide(.25);
    joint.SetLagrangeMultiplier(-.25);
    sys.InsertConstraint(&joint);
    normal.SetTangentialConstraintU(&u);
    normal.SetTangentialConstraintV(&v);
    normal.SetFrictionCoefficient(.5);
    auto row = [&](ChConstraintTwoTuples& r, int k, double seed) {
        auto left = std::make_unique<ChConstraintTuple_1vars<3>>(&a);
        auto right = std::make_unique<ChConstraintTuple_1vars<3>>(&b);
        left->Cq1()(k) = 1.;
        right->Cq1()(k) = -1.;
        r.SetTuples(left.release(), right.release());
        r.SetLagrangeMultiplier(seed);
        r.SetValid(true);
        sys.InsertConstraint(&r);
    };
    row(normal, 0, .5);
    row(u, 1, -.125);
    row(v, 2, .0625);
    sys.EndInsertion();
    s.SetVerbose(false);
    s.Solve(sys);
    if (!s.GetViolationHistory().empty() || !s.GetDeltalambdaHistory().empty())
        throw std::runtime_error("Unexpected violation recording after load");
#if !ADMM_ARCHIVE
    std::cout << ',' << s.GetIterations() << ',' << s.GetError();
#else
    std::cout << ',' << s.GetErrorPrimal() << ',' << s.GetErrorDual();
#endif
    for (auto var : {&a, &b})
        for (int k = 0; k < 3; ++k)
            std::cout << ',' << var->State()(k);
    for (auto c : sys.GetConstraints())
        std::cout << ',' << c->GetLagrangeMultiplier();
    std::cout << '\n';
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 5; ++id) {
        bool pointer = id % 2;
        auto original = std::make_shared<Solver>();
        configure(*original, id);
        auto json = pointer ? save(original) : save(*original);
        auto name = std::string("/") + ARCHIVE_PREFIX + "-" + std::to_string(id) + ".json";
        if (argc == 2)
            std::ofstream(std::string(argv[1]) + name) << json;
        std::ifstream in(std::string(argv[argc-1]) + name);
        if (!in)
            throw std::runtime_error("Missing archive " + name);
        ChArchiveInJSON archive(in);
        std::shared_ptr<Solver> solver;
        if (pointer) {
            archive >> CHNVP(solver);
        } else {
            solver = std::make_shared<Solver>();
            archive >> CHNVP(*solver, "solver");
        }
#if APGD_ARCHIVE || PJACOBI_ARCHIVE || PSOR_ARCHIVE
        if (!solver || solver->GetTypeAsString() != original->GetTypeAsString() || solver->GetError() != 0.)
#elif BB_ARCHIVE
        if (!solver || solver->GetTypeAsString() != "BARZILAIBORWEIN" || solver->GetError() != 1e30)
#else
        if (!solver || solver->GetTypeAsString() != "ADMM" || solver->GetAcceleration() != ChSolverADMM::BASIC)
#endif
            throw std::runtime_error("Incorrect restored solver " + name);
        auto round_trip = pointer ? save(solver) : save(*solver);
        if (round_trip != json)
            throw std::runtime_error("Changed fields in " + name);
        auto& s = *solver;
        std::cout << id << ',' << pointer << ',' << s.GetMaxIterations() << ',' << s.GetTolerance()
                  << ',' << s.GetOmega() << ',' << s.GetSharpnessLambda();
#if BB_ARCHIVE
        std::cout << ',' << s.GetMaxStepsArmijoLineSearch() << ',' << s.GetMaxStepsArmijoBacktrace();
#elif ADMM_ARCHIVE
        std::cout << ',' << s.GetDiagonalPreconditioner()
                  << ',' << s.GetRho() << ',' << s.GetRhoBilaterals() << ',' << s.GetSigma()
                  << ',' << s.GetStepAdjustEach() << ',' << s.GetStepAdjustThreshold()
                  << ',' << s.GetStepAdjustMaxfactor() << ',' << s.GetTolerancePrimal() << ',' << s.GetToleranceDual()
                  << ',' << s.GetStepAdjustPolicy() << ',' << s.GetAcceleration();
#endif
        solve(s);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -D"${SOLVER_ARCHIVE:-ADMM}_ARCHIVE"=1 -DARCHIVE_PREFIX=\"$prefix\" \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/solver.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/solver"
"$tmp/solver" "$out" "${@:3}" > "$out/cpp.csv"
if [[ $# == 2 ]]; then
    # Remove trailing whitespace from Chrono's pretty-printed JSON fixtures.
    sed -i 's/[[:blank:]]*$//' "$out"/"$prefix"-*.json
fi
