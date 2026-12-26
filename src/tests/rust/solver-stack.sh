#!/usr/bin/env bash
# Usage: bash solver-stack.sh BUILD OUT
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
if [[ ${3:-} == admm* ]]; then
    echo '#define CHRONO_STACK_ADMM' > "$tmp/stack.cpp"
fi
if [[ ${3:-} == admm-direct ]]; then
    echo '#define CHRONO_STACK_ADMM_DIRECT' >> "$tmp/stack.cpp"
fi
cat >> "$tmp/stack.cpp" <<'CPP'
#ifdef CHRONO_STACK_ADMM
#include "chrono/solver/ChSolverADMM.h"
#endif
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBodyEasy.h"
#include <algorithm>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
CPP
# Use the actual demo builders, omitting textures and text output.
sed -n '/^std::vector<.*mspheres;/,/^int main(/{ /^int main(/!p; }' \
    "$root/src/demos/mbs/demo_MBS_convergence.cpp" |
    sed '/SetTexture/d; /std::cout/,/;/d' >> "$tmp/stack.cpp"
cat >> "$tmp/stack.cpp" <<'CPP'
void emit(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); ++i)
        std::cout << ',' << v[i];
}
class Stack : public ChSolverBB {
    int step = 0;
  public:
    double Solve(ChSystemDescriptor& d) override {
        if (++step == 1 || step == 4) {
            const int n = d.CountActiveVariables(), m = d.CountActiveConstraints();
            if (n != 96 || m != 45)
                throw std::runtime_error("expected 15 contacts and 16 moving spheres");
#ifdef CHRONO_STACK_ADMM
            // Final snapshot only. Exercise sliding and nonzero compliance.
            if (step == 4) {
                d.GetConstraints()[1]->SetRightHandSide(.3);
                d.GetConstraints()[2]->SetRightHandSide(-.4);
                d.GetConstraints()[0]->SetComplianceTerm(.002);
            }
#endif
            ChSparseMatrix J(m, n);
            d.PasteConstraintsJacobianMatrixInto(J);
            ChVectorDynamic<> inv, free, b(m);
            for (auto* v : d.GetVariables()) {
                if (v->IsActive()) {
                    ChVectorDynamic<> unit = ChVectorDynamic<>::Ones(v->GetDOF());
                    v->ComputeMassInverseTimesVector(v->State(), unit);
                }
            }
            d.FromVariablesToVector(inv);
            d.SchurComplementUpdateConstraints(true);
            d.SchurComplementRHS(b, &free);
            std::cout << step << ',' << n << ',' << m << ',' << double(.4f);
            emit(inv);
            emit(free);
            for (int i = 0; i < m; ++i) {
                auto* c = d.GetConstraints().at(i);
                if (c->GetMode() != ChConstraint::Mode::FRICTION || !c->IsActive())
                    throw std::runtime_error("unexpected constraint");
                // Keep full six-component blocks for Eigen's rigid dot products.
                std::vector<bool> active(n / 6);
                for (int j = 0; j < n; ++j)
                    if (J.coeff(i,j) != 0)
                        active[j / 6] = true;
                int count = 6 * std::count(active.begin(), active.end(), true);
                std::cout << ',' << c->GetRightHandSide() << ',' << c->GetComplianceTerm() << ',' << count;
                for (int j = 0; j < n; ++j)
                    if (active[j / 6])
                        std::cout << ',' << j << ',' << J.coeff(i,j);
            }
#ifdef CHRONO_STACK_ADMM_DIRECT
            // The constructor with a direct solver: kind of the solver, diagonal preconditioner, mode, limit.
            for (int kind : {0, 1}) for (bool precondition : {false, true}) for (int mode : {0, 1, 2, 3}) {
                std::shared_ptr<ChDirectSolverLS> engine;
                if (kind == 0)
                    engine = chrono_types::make_shared<ChSolverSparseLU>();
                else
                    engine = chrono_types::make_shared<ChSolverSparseQR>();
                ChSolverADMM s(engine);
                s.EnableWarmStart(false);
                s.SetDiagonalPreconditioner(precondition);
                s.SetAcceleration(mode >= 2 ? ChSolverADMM::NESTEROV : ChSolverADMM::BASIC);
                s.SetStepAdjustPolicy(mode % 2 ? ChSolverADMM::BALANCED_FAST : ChSolverADMM::NONE);
                s.SetMaxIterations(40);
                s.SetTolerancePrimal(1e-4);
                s.SetToleranceDual(1e-4);
                s.Solve(d);
                ChVectorDynamic<> v, l;
                d.FromVariablesToVector(v);
                d.FromConstraintsToVector(l);
                std::cout << ',' << kind << ',' << precondition << ',' << mode << ',' << s.GetErrorPrimal() << ','
                          << s.GetErrorDual() << ',' << engine->GetNumSetupCalls() << ',' << engine->GetNumSolveCalls();
                emit(v);
                emit(l);
                // The matrix and the unknowns that the last call left in the engine.
                ChVectorDynamic<> diagonal = engine->A().diagonal();
                emit(diagonal);
                emit(engine->x());
            }
#elif defined(CHRONO_STACK_ADMM)
            for (int mode : {0,1,2,3}) {
                for (auto [limit, tol] : {std::pair<int,double>{1,0}, {12,0}, {120,1e-6}, {120,.005}}) {
                    ChSolverADMM s;
                    s.EnableWarmStart(false);
                    s.SetAcceleration(mode >= 2 ? ChSolverADMM::NESTEROV : ChSolverADMM::BASIC);
                    s.SetStepAdjustPolicy(mode % 2 ? ChSolverADMM::BALANCED_FAST : ChSolverADMM::NONE);
                    s.SetMaxIterations(limit);
                    s.SetTolerancePrimal(tol);
                    s.SetToleranceDual(tol);
                    s.SetRecordViolation(true);
                    s.Solve(d);
                    ChVectorDynamic<> v,l;
                    d.FromVariablesToVector(v);
                    d.FromConstraintsToVector(l);
                    // GetIterations is a zero-based index updated AFTER the
                    // convergence break. Count actual completed trials instead.
                    auto& history = s.GetViolationHistory();
                    int iterations = limit;
                    while (iterations && history[iterations-1] == 0) --iterations;
                    std::cout << ',' << mode << ',' << limit << ',' << tol << ',' << iterations
                              << ',' << s.GetErrorPrimal() << ',' << s.GetErrorDual();
                    emit(v);
                    emit(l);
                }
            }
#else
            // Cold solves on exactly the same assembled descriptor. Method 0
            // APGD, 1 BB with the default preconditioner, 2 BB without it.
            for (int method : {0, 1, 2}) {
                ChSolverAPGD apgd;
                ChSolverBB bb;
                if (method == 2)
                    bb.EnableDiagonalPreconditioner(false);
                ChIterativeSolverVI& s = method ? static_cast<ChIterativeSolverVI&>(bb)
                                                : static_cast<ChIterativeSolverVI&>(apgd);
                s.EnableWarmStart(false);
                for (auto [limit, tol] : {std::pair<int,double>{1,0}, {120,0}, {120,1e-6}, {120,.02}}) {
                    s.SetMaxIterations(limit);
                    s.SetTolerance(tol);
                    s.Solve(d);
                    ChVectorDynamic<> v, l;
                    d.FromVariablesToVector(v);
                    d.FromConstraintsToVector(l);
                    auto residual = s.GetError();
                    std::cout << ',' << method << ',' << limit << ',' << tol << ',' << s.GetIterations()
                              << ',' << residual << ',' << (method ? residual/std::max(1e-10,b.norm()) : residual);
                    emit(v);
                    emit(l);
                }
            }
#endif
            std::cout << '\n';
        }
        return ChSolverBB::Solve(d);
    }
};
int main() {
    ChSystemNSC sys;
    sys.SetGravityY();
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1,1,1);
    create_items(sys);
    auto solver = std::make_shared<Stack>();
    sys.SetSolver(solver);
    solver->SetTolerance(1e-6);
    solver->SetMaxIterations(120);
    sys.SetMaxPenetrationRecoverySpeed(1e6);
    std::cout << std::setprecision(17);
    for (int step = 0; step < 4; ++step) {
        align_spheres();
        sys.DoStepDynamics(.005);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/stack.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/stack"
"$tmp/stack" > "$out/cpp.csv"
